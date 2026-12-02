// A battery pack: cells wired s in series, p in parallel, plus the metal.
// Port of aether/model/pack.py.
//
//     series   adds volts        u_pack = s * u_cell
//     parallel adds amps         i_cell = i_pack / p
//     together                   r_pack = r_cell * s / p, plus busbars, connectors, fuse, lead
//
// simplification: ONE shared Cell object, so every cell is identical and stays identical. No
// imbalance, no weak cell, no per-cell fault, and therefore nothing for a balancer to do.
// Fine for sizing. Swap for a grid of cells when imbalance is the question.
#pragma once

#include "aether/cell.hpp"

namespace aether {

// What Powertrain asks of whatever sits on the DC bus. Python uses duck typing here; three
// things fill the slot (Pack, RotorShare, Supply), so this is a real interface, not a single
// implementation one.
struct PowerSource {
    virtual ~PowerSource() = default;
    virtual double terminal_voltage(double i_load) const = 0;
    virtual double p_loss(double i_load) const = 0;
    virtual double discharge(double i_load, double dt) = 0;
    virtual double soc() const = 0;
    // whole battery mass, used by Powertrain::battery_weight_penalty
    virtual double mass_kg(double packaging_factor = 1.10) const = 0;
};

struct Pack : PowerSource {
    Cell_simple* cell;   // not owned: the cell is shared by reference, as in Python
    int series;
    int parallel;

    // calibration knob: busbars, connectors, fuse, contactor and the lead to the ESC. On a
    // small pack this is easily 10-20 mohm, comparable to the cells themselves. Measure it,
    // do not leave it at zero.
    double r_wiring;     // ohm, in series with the whole pack

    // Throws std::invalid_argument for n_series < 1, n_parallel < 1 or r_wiring < 0.
    // (Python also rejects non-integer counts like 2.5; an int parameter cannot express that.)
    Pack(Cell_simple& cell, int n_series = 1, int n_parallel = 1, double r_wiring = 0.0);

    // ------------------------------------------------------------- electrical
    double cell_current(double i_load) const;           // parallel splits the current
    double u_ocv() const;                               // pack open-circuit voltage
    double terminal_voltage(double i_load) const override;
    double sag(double i_load) const;                    // volts the load costs you
    double r_internal() const;                          // cells plus wiring (ohm)
    double p_loss(double i_load) const override;        // cells plus wiring (W)
    double power(double i_load) const;                  // W out of the terminals

    // ------------------------------------------------------------------ sizing
    double mass_kg(double packaging_factor = 1.10) const override;
    double specific_energy_wh_kg(double packaging_factor = 1.10) const;
    double capacity_ah() const;
    // open-circuit energy: integrates the OCV curve over the whole SOC range, restores soc.
    // simplification: real deliverable energy is less, by whatever the IR loss is at your
    // actual current.
    double energy_wh() const;
    double voltage_at_current(double i_load) const;

    // ------------------------------------------------------------------ limits
    double i_max() const;                               // parallel * cell.i_max
    bool over_current(double i_load) const;
    double temperature(double i_load, double ambient_c = 25.0) const;   // wiring heat not included

    // ------------------------------------------------------------------- state
    double soc() const override;
    // one shared Cell: calling this twice in a timestep drains the pack twice
    double discharge(double i_load, double dt) override;
    bool is_empty() const;
};

}  // namespace aether

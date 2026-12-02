// One battery cell, Rint model. Port of aether/model/cell.py.
//
// Physics direction, and it only goes this way:
//     soc  ->  u_ocv  ->  u_terminal = u_ocv - I * r_internal
// Series and parallel scaling belongs in Pack. This class is one cell.
//
// Two variants. They differ in ONE method, u_ocv():
//     Cell_simple     straight line between u_empty and u_full
//     Cell_advanced   interpolated from a measured OCV table
#pragma once

#include <string>
#include <vector>

namespace aether {

struct Cell_simple {
    // --- what the cell is ---
    std::string chemistry;   // e.g. "LiPo", "NMC", "LFP". label for traceability
    double capacity_ah;      // nominal capacity (Ah)
    double r_internal;       // internal resistance (ohm)
    double u_full;           // OCV at soc = 1 (V)
    double u_empty;          // OCV at soc = 0 (V)
    double i_max;            // discharge limit (A)
    double mass_kg;          // cell mass (kg)

    // calibration knob: real cells sit in real airflow. measure this, do not trust it.
    double r_thermal;        // thermal resistance to ambient (degC/W)

    // --- what changes while running ---
    double soc;              // 0.0 to 1.0

    Cell_simple(std::string chemistry, double capacity_ah, double r_internal, double u_full,
                double u_empty, double i_max, double r_thermal = 0.1, double soc = 1.0,
                double mass_kg = 0.050);
    virtual ~Cell_simple() = default;

    // simplification: linear OCV. a real LiPo sits near 3.7 V across most of its range then
    // falls off a cliff. use Cell_advanced with a measured table when that matters.
    virtual double u_ocv() const;

    double terminal_voltage(double i_load) const;   // positive i_load = discharging
    double p_loss(double i_load) const;             // heat generated inside the cell (W)

    // simplification: no thermal mass, so this jumps instantly to the final value. valid for
    // steady operating points, not for transients.
    double temperature(double i_load, double ambient_c = 25.0) const;

    bool over_current(double i_load) const;         // reports, does not throw

    double discharge(double i_load, double dt);     // coulomb counting, soc clamped to [0, 1]
    bool is_empty() const;
};

// Same cell, but OCV comes from a measured table instead of a straight line.
// soc_points must be in 0..1 and strictly increasing. Throws std::invalid_argument otherwise.
//
// simplification: no hysteresis (charge OCV sits a few mV above discharge), and the table is
// valid only at the temperature it was measured at.
struct Cell_advanced : Cell_simple {
    std::vector<double> soc_points;
    std::vector<double> ocv_points;

    Cell_advanced(std::string chemistry, double capacity_ah, double r_internal,
                  std::vector<double> soc_points, std::vector<double> ocv_points, double i_max,
                  double r_thermal = 0.1, double soc = 1.0, double mass_kg = 0.050);

    // linear interpolation, clamped outside the table (no extrapolation past the data)
    double u_ocv() const override;
};

// One chemistry of data/ocv_tables.json. NOMINAL SHAPES, NOT MEASURED DATA (see the
// _provenance block in that file). Throws std::runtime_error if the file or chemistry is missing.
struct OcvTable {
    std::vector<double> soc_points;
    std::vector<double> ocv_points;
};
OcvTable load_ocv_table(const std::string& chemistry);

}  // namespace aether

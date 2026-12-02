// The compute part of the demo and figure scripts, as functions that return data. No plotting and no
// printing: the app draws. Ports of
//     aether/analysis/readme_figures.py   build_powertrain, operating_point_figure, chain_sweep_figure, validation_figure
//     aether/analysis/capacity_demo.py    capacity_demo
//     aether/analysis/load_types_demo.py  load_types_demo
// Every struct holds the series the Python plots (x axis, y series, with units in the comments) and
// the label texts it builds from numbers. Static titles and axis texts are copied from the Python
// so the UI can use them, they are not part of the golden comparison.
//
// The readme figures, as they appear in Python, plot with matplotlib colours and line widths: those
// are not carried over.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "aether/cell.hpp"
#include "aether/inverter.hpp"
#include "aether/motor.hpp"
#include "aether/pack.hpp"
#include "aether/powertrain.hpp"
#include "aether/propeller.hpp"

namespace aether {

// A complete chain that owns its parts: cell -> pack -> inverter -> motor -> propeller. The
// Powertrain points at the members, so the rig cannot be copied or moved: keep it behind the
// unique_ptr the builders return. powertrain.pack may be pointed at something else (a Supply).
struct PowertrainRig {
    Cell_simple cell;
    Pack pack;
    Inverter inverter;
    Motor motor;
    Propeller propeller;
    Powertrain powertrain;

    PowertrainRig(const Cell_simple& cell, int n_series, int n_parallel, double r_wiring, const Inverter& inverter,
                  const Motor& motor, const Propeller& propeller)
        : cell(cell), pack(this->cell, n_series, n_parallel, r_wiring), inverter(inverter), motor(motor), propeller(propeller),
          powertrain(pack, this->inverter, this->motor, &this->propeller) {}
    PowertrainRig(const PowertrainRig&) = delete;
    PowertrainRig& operator=(const PowertrainRig&) = delete;
};

// readme_figures.build_powertrain: 6S2P LiPo (3 Ah, 20 mohm, 4.2 V to 3.3 V, 5 mohm wiring), ESC
// (60 A, 30 V, 5 mohm, 16 kHz, 50 uJ at 25 V and 40 A), 900 Kv motor (k_e 0.0106, 60 mohm, 0.8 A
// no load, 7 pole pairs), 10x4.5 propeller (c_t 0.10). soc is the pack's state of charge 0..1,
// c_q the propeller torque coefficient (the calibration knob).
std::unique_ptr<PowertrainRig> build_powertrain(double soc = 1.0, double c_q = 0.0075);

// ------------------------------------------------------------------ figure 1: operating point
// Where the shaft settles: the motor torque-speed line crossing the propeller load line.
struct MotorLine {
    double duty = 0.0;                  // 0..1
    double shade = 0.0;                 // opacity the Python draws the line with (0.45, 0.7, 1.0)
    std::vector<double> rpm;            // x, rpm. from 0 until the motor torque falls below -0.02 Nm
    std::vector<double> torque;         // y, Nm, motor torque at that rpm and this duty
    double settle_rpm = 0.0;            // rpm, where the shaft settles (solve_loaded)
    double settle_torque_nm = 0.0;      // Nm
    double settle_thrust_n = 0.0;       // N
    std::string annotation;             // "duty 0.4\n4237 rpm\n2.5 N"
};

struct OperatingPointFigure {
    std::string title, x_label, y_label;
    std::vector<double> rpm;            // x, rpm: 0, 100, ... 16900
    std::vector<double> prop_torque;    // y, Nm: the propeller load line at each rpm (rises as rpm^2)
    std::vector<MotorLine> motor_lines; // duty 0.4, 0.7, 1.0
    double x_max = 16500.0, y_max = 0.85;   // axis limits the Python uses (rpm, Nm)
};
OperatingPointFigure operating_point_figure();

// ------------------------------------------------------------------ figure 2: chain sweep
// What the whole chain does as the only input, duty, is swept 0.05 to 1.0 in steps of 0.05.
struct ChainSweepFigure {
    std::string title;                  // "6S2P LiPo -> ESC -> 900 Kv motor -> 10x4.5 propeller"
    std::vector<double> duty;           // x, 0..1
    std::vector<double> rpm;            // y, shaft speed (rpm)
    std::vector<double> thrust_n;       // y, thrust (N)
    std::vector<double> i_dc_a;         // y, pack current (A)
    std::vector<double> u_dc_v;         // y, bus voltage (V), second axis of the current plot
    std::vector<double> eta_total_pct;  // y, pack to shaft efficiency (%)
    std::size_t peak_index = 0;         // index of the first maximum of eta_total_pct
    double peak_eta_pct = 0.0;          // %
    double peak_duty = 0.0;
    std::string peak_label;             // "peak 82.7 % at duty 0.35"
};
ChainSweepFigure chain_sweep_figure();

// ------------------------------------------------------------------ figure 3: validation example
// How a Phase 3 correlation report will read. The "measured" series is SYNTHETIC: the model
// prediction scaled by 1 + 0.02 + 0.06 * duty + a fixed wobble. There is no bench yet.
struct ValidationFigure {
    std::string title;
    std::vector<double> duty;           // x, 0.2 ... 0.9
    std::vector<double> i_pred_a;       // y, model pack current (A)
    std::vector<double> i_meas_a;       // y, SYNTHETIC measured current (A)
    std::vector<double> band_lo_a;      // y, 0.90 * prediction (A), the REQ-01 tolerance band
    std::vector<double> band_hi_a;      // y, 1.10 * prediction (A)
    std::vector<double> error_pct;      // y of the bar chart, (meas - pred) / pred * 100 (%)
    std::vector<bool> outside_band;     // |error| > 10 %: the Python colours the bar red
    std::vector<std::string> point_labels;   // "P1" ... "P8", the bar chart's x tick labels
    double mean_error_pct = 0.0;        // %
    std::string mean_label;             // "mean +4.5 %"
    std::string suspects;               // "suspects from spec_1.json:\nR_phase, inverter loss model" (fixed text)
};
ValidationFigure validation_figure();

// ------------------------------------------------------------------ capacity demo
// Two cells, identical chemistry and OCV table, different capacity, discharged at the same current.
// Against SOC the curves are identical, against time everything changes.
struct DischargeCurve {
    double capacity_ah = 0.0;
    std::vector<double> t_min;          // x of the time plot, minutes (first value 0)
    std::vector<double> soc_pct;        // x of the SOC plot, % (soc * 100)
    std::vector<double> u_term_v;       // y, terminal voltage (V) at the demo current
    double runtime_min = 0.0;           // t_min.back()
    std::string annotation;             // "1 Ah / 6 A\n= 10 min"
};
struct CapacityDemo {
    double current_a = 0.0;             // A, the same for both cells
    double dt_s = 0.0;                  // s per step
    DischargeCurve small_cell;          // 1.0 Ah
    DischargeCurve big_cell;            // 3.0 Ah
    double runtime_ratio = 0.0;         // big / small, 3.0 for equal OCV curves
    // the four asserts of the Python script: runtimes capacity / current * 60 min within 0.1 min,
    // the ratio within 0.01 of 3, and the same maximum voltage within 1e-9 V
    bool checks_pass = false;
};
// Throws std::invalid_argument if current_a <= 0 or dt_s <= 0 (the Python loop would never end).
CapacityDemo capacity_demo(double current_a = 6.0, double dt_s = 1.0);

// ------------------------------------------------------------------ load types demo
// Three ways to load the same 3 Ah NMC cell, all starting at the same current.
struct LoadRun {
    std::string label;                  // "constant resistance", "constant current", "constant power"
    std::string mode;                   // "CR", "CC", "CP"
    double setpoint = 0.0;              // ohm (CR), A (CC), W (CP)
    std::vector<double> t_min;          // x, minutes, time at the START of each step
    std::vector<double> i_a;            // y, cell current (A)
    std::vector<double> u_v;            // y, terminal voltage (V)
    double runtime_min = 0.0;           // t_min.back(), 0 if the run has no step
    std::string legend;                 // "constant resistance  (28.8 min)"
};
struct LoadTypesDemo {
    double i_start_a = 0.0;             // A, where all three start
    double dt_s = 0.0;
    double r_load_ohm = 0.0;            // the CR setpoint
    double p_load_w = 0.0;              // the CP setpoint
    std::vector<LoadRun> runs;          // CR, CC, CP in this order
    // the asserts of the Python script: CR and CP start at i_start, the resistor droops, constant
    // power climbs, and the runtime order is CR > CC > CP
    bool checks_pass = false;
};
// Throws std::invalid_argument if i_start_a <= 0 or dt_s <= 0.
LoadTypesDemo load_types_demo(double i_start_a = 6.0, double dt_s = 1.0);

}  // namespace aether

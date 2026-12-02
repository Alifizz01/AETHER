// Battery management system. Port of aether/model/bms.py.
//
// Not a physics block. No power flows through it. It reads measurements, guesses what it
// cannot measure, and decides what the pack is allowed to do:   sense -> estimate -> decide -> act
//
// THE RULE: this class may only use what a real BMS can measure.
//     allowed    pack terminal voltage, pack current, temperature, nameplate capacity
//     forbidden  cell.soc   (only estimation_error(), for the test harness, reads it)
#pragma once

#include <string>
#include <vector>

#include "aether/pack.hpp"

namespace aether {

// Default SOC estimator. Integrates measured current, nothing else. Drifts, because it never
// looks at voltage to correct itself.
// simplification: no coulombic efficiency, no self-discharge, no drift model.
// (Python lets a BMS take any estimator object; only this one exists, so there is no interface.)
struct CoulombCounter {
    double capacity_ah;
    double soc;

    explicit CoulombCounter(double capacity_ah, double initial_soc = 1.0)
        : capacity_ah(capacity_ah), soc(initial_soc) {}

    // voltage is accepted and ignored. a real estimator uses it. that is the point.
    double update(double current, double voltage, double dt);
};

// Everything a real BMS can physically read (the dict of BMS.measure).
struct Measurement {
    double u_pack;
    double u_cell;
    double i_pack;
    double temp_c;
};

// The dict returned by BMS.update.
struct BmsStatus {
    double u_pack;
    double u_cell;
    double i_pack;
    double temp_c;
    double soc_estimate;
    std::vector<std::string> faults;       // every latched fault
    std::vector<std::string> new_faults;   // faults seen in this cycle
    std::string state;                     // "OK", "WARNING" or "FAULT"
    bool contactor_closed;
    double current_allowed;
};

struct BMS {
    static constexpr const char* OK = "OK";
    static constexpr const char* WARNING = "WARNING";
    static constexpr const char* FAULT = "FAULT";

    Pack* pack;                  // not owned

    // --- limits: what the pack is allowed to do ---
    double i_max_discharge;      // A, positive
    double i_max_charge;         // A, magnitude
    double u_cell_min;           // V per cell
    double u_cell_max;           // V per cell
    double temp_max_c;           // degC
    double soc_warn;             // warn below this estimated soc

    CoulombCounter estimator;    // nameplate capacity is configured, not measured

    // --- state ---
    bool contactor_closed = true;
    std::vector<std::string> latched_faults;

    BMS(Pack& pack, double i_max_discharge, double i_max_charge, double u_cell_min = 3.0,
        double u_cell_max = 4.25, double temp_max_c = 60.0, double soc_warn = 0.20,
        double initial_soc_guess = 1.0);

    Measurement measure(double i_pack, double ambient_c = 25.0) const;                // sense
    // compare measurements against limits, returns the fault names
    std::vector<std::string> check_limits(const Measurement& m, double soc_est) const;   // decide (soc_est unused, as in Python)
    double current_allowed(bool charging = false) const;
    std::string state() const;
    BmsStatus update(double i_pack, double dt, double ambient_c = 25.0);              // one cycle
    // only a human or a supervisor clears a latched fault
    void reset_faults();
    // estimated soc minus the true soc. Only the test harness may call this.
    double estimation_error() const;
};

}  // namespace aether

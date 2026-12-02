// Steady-state PMSM, back-EMF and losses. Port of aether/model/motor.py.
#pragma once

#include <string>

namespace aether {

// Everything the motor does at one instant (the dict of Motor.operating_point).
struct MotorPoint {
    double omega;          // rad/s
    double e_back;         // V
    double v_drop;         // V
    double torque;         // Nm
    double P_in;           // W
    double P_out;          // W
    double P_copper;       // W
    double P_noload;       // W
    double eta;
    double I;              // phase current (A)
    bool over_current;
};

struct Motor {
    std::string name;
    double k_e;            // back EMF constant (V/rad/s)
    double R_phase;        // phase resistance (ohm)
    double i_no_load;      // no-load current (A)
    int pole_pairs;
    double i_max;          // maximum current (A)
    double v_max;          // maximum voltage (V)
    double k_t;            // torque constant (Nm/A). Set equal to k_e at construction, as in
                           // Python; a later change of k_e does not move it.
    double r_thermal;      // calibration knob: thermal resistance to ambient (degC/W). measure this.
    bool broken_flag = false;

    Motor(std::string name, double k_e, double R_phase, double i_no_load, int pole_pairs,
          double i_max, double v_max, double r_thermal = 0.5);

    void flag_broken() { broken_flag = true; }

    // rpm in, terminal voltage in (u_ac from the inverter). Reports over_current, never throws.
    MotorPoint operating_point(double rpm, double u_terminal) const;

    // simplification: no thermal mass, so this jumps straight to the final value.
    double thermal_model(double I, double ambient_temp = 25.0) const;
};

}  // namespace aether

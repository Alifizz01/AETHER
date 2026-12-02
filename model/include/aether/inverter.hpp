// Three-phase inverter, averaged over one PWM period. Port of aether/model/inverter.py.
//
//     u_ac = d * u_dc                          voltage scales down by d
//     i_dc = (u_ac * i_ac + P_loss) / u_dc     current scales up by 1/d, plus the losses
//
// u_dc and i_ac are NOT attributes. The pack decides u_dc, the motor decides i_ac. Only the
// hardware lives on the object.
#pragma once

#include <string>

namespace aether {

struct InverterPoint {
    double u_ac;
    double i_ac;
    double i_dc;
    double p_ac;
    double p_dc;
    double p_conduction;
    double p_switching;
    double p_loss;
    double eta;
    bool over_current;
    bool over_voltage;
};

struct Inverter {
    std::string name;
    double i_max;           // phase current limit (A)
    double u_max;           // bus voltage rating (V)

    // --- calibration knobs: fit these to bench data, do not trust datasheets ---
    double r_ds_on;         // one device on-resistance (ohm)
    int n_conducting;       // devices carrying current at once (2 for six-step)
    double f_sw;            // switching frequency (Hz)
    double e_sw;            // bridge switching energy per cycle (J)
    double u_sw_ref;        // bus voltage e_sw was measured at (V)
    double i_sw_ref;        // phase current e_sw was measured at (A)

    Inverter(std::string name, double i_max, double u_max, double r_ds_on = 0.010,
             int n_conducting = 2, double f_sw = 10000.0, double e_sw = 1.0e-4,
             double u_sw_ref = 48.0, double i_sw_ref = 40.0);

    // AC voltage the motor sees. Throws std::invalid_argument if duty is outside 0..1.
    double ac_voltage(double u_dc, double duty) const;
    double output_voltage(double u_dc, double duty) const { return ac_voltage(u_dc, duty); }

    double p_conduction(double i_ac) const;    // ohmic loss, grows with I^2
    // simplification: switching energy scales linearly with bus voltage and phase current from
    // the reference point where e_sw was measured. real E_on/E_off are mildly non-linear.
    // good enough to fit a knob to.
    double p_switching(double u_dc, double i_ac) const;
    double p_loss(double u_dc, double i_ac) const;

    // u_dc from the pack, i_ac from the motor, duty is yours. Throws std::invalid_argument
    // if duty is outside 0..1.
    InverterPoint operating_point(double u_dc, double duty, double i_ac) const;

    bool over_current(double i_ac) const;      // reports, does not throw
};

}  // namespace aether

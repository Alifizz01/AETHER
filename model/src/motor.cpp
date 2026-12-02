#include "aether/motor.hpp"

#include <cmath>
#include <utility>

#include "aether/numeric.hpp"

namespace aether {

Motor::Motor(std::string name_, double k_e_, double R_phase_, double i_no_load_, int pole_pairs_,
             double i_max_, double v_max_, double r_thermal_)
    : name(std::move(name_)), k_e(k_e_), R_phase(R_phase_), i_no_load(i_no_load_),
      pole_pairs(pole_pairs_), i_max(i_max_), v_max(v_max_), k_t(k_e_), r_thermal(r_thermal_) {}

MotorPoint Motor::operating_point(double rpm, double u_terminal) const {
    MotorPoint m;
    m.omega = rpm * 2 * PI / 60;
    m.e_back = k_e * m.omega;
    m.v_drop = u_terminal - m.e_back;
    m.I = (u_terminal - m.e_back) / R_phase;
    m.torque = k_t * (m.I - i_no_load);
    m.over_current = m.I > i_max;            // report, do not throw. the analysis layer judges.
    m.P_in = u_terminal * m.I;
    m.P_out = m.torque * m.omega;
    m.P_copper = std::pow(m.I, 2.0) * R_phase;
    m.P_noload = k_t * i_no_load * m.omega;  // friction + iron losses (W)
    m.eta = m.P_in > 0 ? m.P_out / m.P_in : 0.0;
    return m;
}

double Motor::thermal_model(double I, double ambient_temp) const {
    const double power_loss = std::pow(I, 2.0) * R_phase;
    const double temp_rise = power_loss * r_thermal;
    return ambient_temp + temp_rise;
}

}  // namespace aether

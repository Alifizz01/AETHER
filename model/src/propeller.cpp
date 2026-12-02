#include "aether/propeller.hpp"

#include <cmath>
#include <utility>

#include "aether/numeric.hpp"

namespace aether {

namespace {
// revolutions per second. The coefficient model is defined on n, not omega.
double rps(double rpm) { return rpm / 60.0; }
}  // namespace

Propeller::Propeller(std::string name_, double diameter_in_, double pitch_in_, double c_t_,
                     double c_q_, double tip_speed_max_)
    : name(std::move(name_)), diameter_in(diameter_in_), pitch_in(pitch_in_),
      diameter(diameter_in_ * INCH_TO_M), pitch(pitch_in_ * INCH_TO_M), c_t(c_t_), c_q(c_q_),
      tip_speed_max(tip_speed_max_) {}

double Propeller::disk_area() const { return PI * std::pow(diameter / 2.0, 2.0); }

double Propeller::thrust(double rpm, double rho) const {
    return c_t * rho * std::pow(rps(rpm), 2.0) * std::pow(diameter, 4.0);
}

double Propeller::torque(double rpm, double rho) const {
    return c_q * rho * std::pow(rps(rpm), 2.0) * std::pow(diameter, 5.0);
}

double Propeller::power(double rpm, double rho) const {
    return 2.0 * PI * rps(rpm) * torque(rpm, rho);
}

double Propeller::rpm_for_thrust(double thrust_, double rho) const {
    if (thrust_ <= 0) return 0.0;
    const double n = std::sqrt(thrust_ / (c_t * rho * std::pow(diameter, 4.0)));
    return n * 60.0;
}

double Propeller::tip_speed(double rpm) const { return PI * diameter * rps(rpm); }

bool Propeller::over_tip_speed(double rpm) const { return tip_speed(rpm) > tip_speed_max; }

double Propeller::figure_of_merit(double rpm, double rho) const {
    const double t = thrust(rpm, rho);
    const double p = power(rpm, rho);
    if (t <= 0 || p <= 0) return 0.0;
    const double p_ideal = std::pow(t, 1.5) / std::sqrt(2.0 * rho * disk_area());
    return p_ideal / p;
}

LoadPoint Propeller::operating_point(double rpm, double rho) const {
    LoadPoint p;
    p.rpm = rpm;
    p.rho = rho;
    p.thrust = thrust(rpm, rho);
    p.torque = torque(rpm, rho);
    p.power = power(rpm, rho);
    p.tip_speed = tip_speed(rpm);
    p.figure_of_merit = figure_of_merit(rpm, rho);
    p.over_tip_speed = over_tip_speed(rpm);
    return p;
}

}  // namespace aether

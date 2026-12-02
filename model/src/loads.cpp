#include "aether/loads.hpp"

#include <stdexcept>
#include <utility>

#include "aether/numeric.hpp"

namespace aether {

namespace {
double omega_of(double rpm) { return rpm * 2.0 * PI / 60.0; }
}  // namespace

Brake::Brake(std::string name_, double k_visc_, double t_friction_)
    : name(std::move(name_)), k_visc(k_visc_), t_friction(t_friction_) {
    if (k_visc_ < 0 || t_friction_ < 0)
        throw std::invalid_argument("brake coefficients must be >= 0");
}

double Brake::torque(double rpm, double /*rho*/) const {
    return t_friction + k_visc * omega_of(rpm);
}

LoadPoint Brake::operating_point(double rpm, double rho) const {
    LoadPoint p;
    p.rpm = rpm;
    p.rho = rho;
    p.thrust = 0.0;
    p.torque = torque(rpm, rho);
    p.power = p.torque * omega_of(rpm);
    return p;
}

}  // namespace aether

#include "aether/shared_pack.hpp"

#include <stdexcept>
#include <string>

namespace aether {

RotorShare::RotorShare(Pack& pack_, int n_rotors, double i_other_)
    : pack(&pack_), n(n_rotors), i_other(i_other_) {
    if (n_rotors < 1)
        throw std::invalid_argument("n_rotors must be a positive integer, got " + std::to_string(n_rotors));
}

double RotorShare::terminal_voltage(double i_rotor) const {
    return pack->terminal_voltage(total(i_rotor));
}

double RotorShare::sag(double i_rotor) const { return pack->sag(total(i_rotor)); }

double RotorShare::p_loss(double i_rotor) const {
    const double t = total(i_rotor);
    return t > 0 ? pack->p_loss(t) * i_rotor / t : 0.0;
}

double RotorShare::discharge(double i_rotor, double dt) { return pack->discharge(n * i_rotor, dt); }

double RotorShare::temperature(double i_rotor, double ambient_c) const {
    return pack->temperature(total(i_rotor), ambient_c);
}

bool RotorShare::over_current(double i_rotor) const { return pack->over_current(total(i_rotor)); }

double RotorShare::u_ocv() const { return pack->u_ocv(); }

double RotorShare::soc() const { return pack->soc(); }

bool RotorShare::is_empty() const { return pack->is_empty(); }

double RotorShare::mass_kg(double packaging_factor) const { return pack->mass_kg(packaging_factor); }

double RotorShare::capacity_ah() const { return pack->capacity_ah(); }

}  // namespace aether

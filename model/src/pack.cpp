#include "aether/pack.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace aether {

Pack::Pack(Cell_simple& cell_, int n_series, int n_parallel, double r_wiring_)
    : cell(&cell_), series(n_series), parallel(n_parallel), r_wiring(r_wiring_) {
    if (n_series < 1)
        throw std::invalid_argument("n_series must be a positive integer, got " + std::to_string(n_series));
    if (n_parallel < 1)
        throw std::invalid_argument("n_parallel must be a positive integer, got " + std::to_string(n_parallel));
    if (r_wiring_ < 0)
        throw std::invalid_argument("r_wiring cannot be negative, got " + std::to_string(r_wiring_));
}

double Pack::cell_current(double i_load) const { return i_load / parallel; }

double Pack::u_ocv() const { return series * cell->u_ocv(); }

double Pack::terminal_voltage(double i_load) const {
    return series * cell->terminal_voltage(cell_current(i_load)) - i_load * r_wiring;
}

double Pack::sag(double i_load) const { return u_ocv() - terminal_voltage(i_load); }

double Pack::r_internal() const { return cell->r_internal * series / parallel + r_wiring; }

// There are series * parallel cells, not just parallel. Each carries i_load / parallel.
// Missing the series factor understates pack heat by s.
double Pack::p_loss(double i_load) const {
    const int n_cells = series * parallel;
    return n_cells * cell->p_loss(cell_current(i_load)) + std::pow(i_load, 2.0) * r_wiring;
}

double Pack::power(double i_load) const { return terminal_voltage(i_load) * i_load; }

// n_cells * cell mass * packaging_factor (default 1.10: 10 % extra for busbars, heat shrink,
// wires and connectors)
double Pack::mass_kg(double packaging_factor) const {
    const int n_cells = series * parallel;
    return n_cells * cell->mass_kg * packaging_factor;
}

double Pack::specific_energy_wh_kg(double packaging_factor) const {
    const double m = mass_kg(packaging_factor);
    return m > 0 ? energy_wh() / m : 0.0;
}

double Pack::capacity_ah() const { return parallel * cell->capacity_ah; }

double Pack::energy_wh() const {
    const double saved = cell->soc;
    const int n = 101;
    double total = 0.0;
    for (int k = 0; k < n; ++k) {
        cell->soc = static_cast<double>(k) / (n - 1);
        total += cell->u_ocv();
    }
    cell->soc = saved;
    return series * (total / n) * capacity_ah();
}

double Pack::voltage_at_current(double i_load) const { return terminal_voltage(i_load); }

double Pack::i_max() const { return parallel * cell->i_max; }

bool Pack::over_current(double i_load) const { return std::fabs(i_load) > i_max(); }

double Pack::temperature(double i_load, double ambient_c) const {
    return cell->temperature(cell_current(i_load), ambient_c);
}

double Pack::soc() const { return cell->soc; }

double Pack::discharge(double i_load, double dt) { return cell->discharge(cell_current(i_load), dt); }

bool Pack::is_empty() const { return cell->is_empty(); }

}  // namespace aether

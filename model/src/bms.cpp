#include "aether/bms.hpp"

#include <algorithm>

namespace aether {

double CoulombCounter::update(double current, double /*voltage*/, double dt) {
    soc -= (current * dt) / (capacity_ah * 3600.0);
    soc = std::min(1.0, std::max(0.0, soc));
    return soc;
}

BMS::BMS(Pack& pack_, double i_max_discharge_, double i_max_charge_, double u_cell_min_,
         double u_cell_max_, double temp_max_c_, double soc_warn_, double initial_soc_guess)
    : pack(&pack_), i_max_discharge(i_max_discharge_), i_max_charge(i_max_charge_),
      u_cell_min(u_cell_min_), u_cell_max(u_cell_max_), temp_max_c(temp_max_c_),
      soc_warn(soc_warn_),
      estimator(pack_.cell->capacity_ah * pack_.parallel, initial_soc_guess) {}

Measurement BMS::measure(double i_pack, double ambient_c) const {
    Measurement m;
    m.u_pack = pack->terminal_voltage(i_pack);
    m.u_cell = m.u_pack / pack->series;
    m.i_pack = i_pack;
    m.temp_c = pack->cell->temperature(i_pack / pack->parallel, ambient_c);
    return m;
}

std::vector<std::string> BMS::check_limits(const Measurement& m, double /*soc_est*/) const {
    std::vector<std::string> faults;
    if (m.u_cell < u_cell_min) faults.push_back("UNDER_VOLTAGE");
    if (m.u_cell > u_cell_max) faults.push_back("OVER_VOLTAGE");
    if (m.i_pack > i_max_discharge) faults.push_back("OVER_CURRENT_DISCHARGE");
    if (-m.i_pack > i_max_charge) faults.push_back("OVER_CURRENT_CHARGE");
    if (m.temp_c > temp_max_c) faults.push_back("OVER_TEMPERATURE");
    return faults;
}

double BMS::current_allowed(bool charging) const {
    if (!contactor_closed) return 0.0;
    return charging ? i_max_charge : i_max_discharge;
}

std::string BMS::state() const {
    if (!latched_faults.empty()) return FAULT;
    if (estimator.soc < soc_warn) return WARNING;
    return OK;
}

BmsStatus BMS::update(double i_pack, double dt, double ambient_c) {
    const Measurement m = measure(i_pack, ambient_c);
    const double soc_est = estimator.update(i_pack, m.u_pack, dt);

    const std::vector<std::string> faults = check_limits(m, soc_est);
    for (const auto& f : faults)
        if (std::find(latched_faults.begin(), latched_faults.end(), f) == latched_faults.end())
            latched_faults.push_back(f);   // latch: a fault does not clear itself

    if (!latched_faults.empty()) contactor_closed = false;   // act

    BmsStatus s;
    s.u_pack = m.u_pack;
    s.u_cell = m.u_cell;
    s.i_pack = m.i_pack;
    s.temp_c = m.temp_c;
    s.soc_estimate = soc_est;
    s.faults = latched_faults;
    s.new_faults = faults;
    s.state = state();
    s.contactor_closed = contactor_closed;
    s.current_allowed = current_allowed();
    return s;
}

void BMS::reset_faults() {
    latched_faults.clear();
    contactor_closed = true;
}

double BMS::estimation_error() const { return estimator.soc - pack->cell->soc; }

}  // namespace aether

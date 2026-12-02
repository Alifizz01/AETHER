#include "aether/inverter.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace aether {

namespace {
void check_duty(double duty) {
    if (!(0.0 <= duty && duty <= 1.0))
        throw std::invalid_argument("duty must be between 0 and 1, got " + std::to_string(duty));
}
}  // namespace

Inverter::Inverter(std::string name_, double i_max_, double u_max_, double r_ds_on_,
                   int n_conducting_, double f_sw_, double e_sw_, double u_sw_ref_,
                   double i_sw_ref_)
    : name(std::move(name_)), i_max(i_max_), u_max(u_max_), r_ds_on(r_ds_on_),
      n_conducting(n_conducting_), f_sw(f_sw_), e_sw(e_sw_), u_sw_ref(u_sw_ref_),
      i_sw_ref(i_sw_ref_) {}

double Inverter::ac_voltage(double u_dc, double duty) const {
    check_duty(duty);
    return duty * u_dc;
}

double Inverter::p_conduction(double i_ac) const {
    return n_conducting * std::pow(i_ac, 2.0) * r_ds_on;
}

double Inverter::p_switching(double u_dc, double i_ac) const {
    return (f_sw * e_sw * (u_dc / u_sw_ref) * (std::fabs(i_ac) / i_sw_ref));
}

double Inverter::p_loss(double u_dc, double i_ac) const {
    return p_conduction(i_ac) + p_switching(u_dc, i_ac);
}

InverterPoint Inverter::operating_point(double u_dc, double duty, double i_ac) const {
    check_duty(duty);
    InverterPoint o;
    o.u_ac = duty * u_dc;
    o.i_ac = i_ac;
    o.p_ac = o.u_ac * i_ac;
    o.p_loss = p_loss(u_dc, i_ac);
    o.p_dc = o.p_ac + o.p_loss;
    o.i_dc = u_dc > 0 ? o.p_dc / u_dc : 0.0;
    o.eta = o.p_dc > 0 ? o.p_ac / o.p_dc : 0.0;
    o.p_conduction = p_conduction(i_ac);
    o.p_switching = p_switching(u_dc, i_ac);
    o.over_current = over_current(i_ac);
    o.over_voltage = u_dc > u_max;
    return o;
}

bool Inverter::over_current(double i_ac) const { return std::fabs(i_ac) > i_max; }

}  // namespace aether

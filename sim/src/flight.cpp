#include "aether/flight.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "aether/numeric.hpp"

namespace aether {

namespace {
const double RAD_TO_DEG = 180.0 / PI;   // math.degrees
constexpr double INF = std::numeric_limits<double>::infinity();
}  // namespace

double air_density(double altitude_m, double temp_c) {
    const double p = 101325.0 * std::pow(1.0 - 2.25577e-5 * altitude_m, 5.25588);
    return p / (R_AIR * (temp_c + 273.15));
}

StationKeeping station_keeping(double mass_kg, double wind_ms, double rho, double cda_m2,
                               int n_rotors, double g) {
    StationKeeping sk;
    sk.weight_n = mass_kg * g;
    sk.drag_n = 0.5 * rho * cda_m2 * (wind_ms * wind_ms);
    sk.total_thrust_n = std::hypot(sk.weight_n, sk.drag_n);
    sk.thrust_per_rotor_n = sk.total_thrust_n / n_rotors;
    sk.tilt_deg = std::atan2(sk.drag_n, sk.weight_n) * RAD_TO_DEG;
    return sk;
}

double gust(double t, double mean_ms, double intensity) {
    if (mean_ms <= 0) return 0.0;
    const double w = (0.5 * std::sin(2 * PI * t / 7.3) + 0.3 * std::sin(2 * PI * t / 2.9 + 1.0) +
                      0.2 * std::sin(2 * PI * t / 1.3 + 2.0));
    return std::max(0.0, mean_ms * (1.0 + intensity * w));
}

std::vector<std::string> FlightRecord::warnings() const {
    std::vector<std::string> w;
    if (warn.motor_over_current) w.push_back("motor over-current");
    if (warn.esc_over_current) w.push_back("ESC over-current");
    if (warn.pack_over_current) w.push_back("pack over-current");
    if (warn.tip_speed) w.push_back("propeller tip speed");
    if (warn.low_headroom) w.push_back("low thrust headroom (<1.3x)");
    return w;
}

LiveFlight::LiveFlight(const nlohmann::json& spec, int n_rotors, std::size_t history)
    : n(n_rotors), history_len(history), spec_(spec) {
    reset();
}

void LiveFlight::reset() {
    // _build(): new cell, pack and chain, so the pack is full again
    auto v = build_vehicle(spec_);
    if (!v->propeller) throw std::invalid_argument("LiveFlight: spec has no propeller block");
    auto share = std::make_unique<RotorShare>(*v->pack, n);
    auto pt = std::make_unique<Powertrain>(*share, *v->inverter, *v->motor, v->propeller.get());
    pt_ = std::move(pt);
    share_ = std::move(share);
    vehicle_ = std::move(v);

    t = 0.0;
    status = "FLYING";
    reason.clear();
    last.reset();
    history.clear();
}

double LiveFlight::total_mass() const {
    return controls.dry_mass_kg + controls.payload_kg + pack().mass_kg();
}

const FlightRecord* LiveFlight::step(double dt) {
    if (status != "FLYING") return last ? &*last : nullptr;
    const FlightControls& c = controls;
    const double rho = air_density(c.altitude_m, c.temp_c);
    const double wind = gust(t, c.wind_ms, c.gust);
    const StationKeeping sk = station_keeping(total_mass(), wind, rho, c.cda_m2, n);
    const double ceiling = pt_->solve_loaded(1.0, rho).thrust;
    double duty;
    try {
        duty = pt_->duty_for_thrust(sk.thrust_per_rotor_n, rho);
    } catch (const ThrustUnreachable&) {
        status = "LANDED";
        reason = strf("Thrust unreachable: %.2f N needed per rotor, %.2f N available at full throttle",
                      sk.thrust_per_rotor_n, ceiling);
        return last ? &*last : nullptr;
    }
    const Point p = pt_->solve_loaded(duty, rho);
    const double i_pack = n * p.i_dc;
    const double soc = pack().soc();

    FlightRecord rec;
    static_cast<StationKeeping&>(rec) = sk;
    rec.t = t;
    rec.rho = rho;
    rec.wind_ms = wind;
    rec.duty = duty;
    rec.rpm = p.rpm;
    rec.thrust_per_rotor_actual_n = p.thrust;
    rec.ceiling_per_rotor_n = ceiling;
    rec.headroom = sk.thrust_per_rotor_n > 0 ? ceiling / sk.thrust_per_rotor_n : INF;
    rec.u_dc = p.u_dc;
    rec.i_pack = i_pack;
    rec.i_phase = p.i_ac;
    rec.soc = soc;
    rec.cell_temp_c = pack().temperature(i_pack, c.temp_c);
    rec.p_pack_in = n * p.p_pack_in;
    rec.p_pack_loss = n * p.p_pack_loss;
    rec.p_esc_loss = n * p.p_inverter_loss;
    rec.p_motor_loss = n * p.p_motor_loss;
    rec.p_shaft = n * p.p_mech;
    rec.eta_total = p.eta_total;
    rec.tip_speed = p.tip_speed;
    rec.figure_of_merit = p.figure_of_merit;
    rec.endurance_left_s = i_pack > 0 ? (pack().capacity_ah() * soc / i_pack * 3600.0) : INF;
    rec.warn.motor_over_current = p.motor_over_current;
    rec.warn.esc_over_current = p.inverter_over_current;
    rec.warn.pack_over_current = pack().over_current(i_pack);
    rec.warn.tip_speed = p.over_tip_speed;
    rec.warn.low_headroom = ceiling < 1.3 * sk.thrust_per_rotor_n;
    rec.mass_kg = total_mass();

    pt_->pack->discharge(p.i_dc, dt);     // RotorShare: drains by all rotors' current
    t += dt;
    last = rec;
    history.push_back({rec.t, rec.soc, rec.u_dc, rec.i_pack, rec.tilt_deg, rec.duty, rec.wind_ms, rec.p_pack_in});
    if (history_len > 0 && history.size() > history_len) history.pop_front();
    if (pack().is_empty()) {
        status = "LANDED";
        reason = "Pack empty";
    }
    return &*last;
}

VehicleSummary LiveFlight::vehicle_summary() const {
    VehicleSummary s;
    s.title = spec_title(spec_);
    s.pack = pack_description(spec_);
    s.pack_mass_kg = pack().mass_kg();
    s.energy_wh = pack().energy_wh();
    s.motor = vehicle_->motor->name;
    s.propeller = vehicle_->propeller->name;
    s.tip_speed_max = vehicle_->propeller->tip_speed_max;
    s.rotors = n;
    return s;
}

}  // namespace aether

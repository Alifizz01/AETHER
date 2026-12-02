#include "aether/fixedwing.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "aether/numeric.hpp"

namespace aether {

namespace {
const double RAD_TO_DEG = 180.0 / PI;   // math.degrees
const double DEG_TO_RAD = PI / 180.0;   // math.radians
}  // namespace

Aero cruise(double mass_kg, double v, double rho, const Airframe& af, double climb_ms) {
    if (v == 0.0) throw std::domain_error("cruise: airspeed 0 (Python: ZeroDivisionError)");
    const double s = af.wing_area_m2;
    const double ar = af.span_m * af.span_m / s;
    const double w = mass_kg * G;
    const double gamma = std::asin(std::max(-0.5, std::min(0.5, climb_ms / v)));
    const double q = 0.5 * rho * v * v;
    const double cl = w * std::cos(gamma) / (q * s);
    const double cd_i = cl * cl / (PI * af.oswald_e * ar);
    const double cd = af.cd0 + cd_i;
    const double a = 2 * PI / (1 + 2 / (af.oswald_e * ar));

    Aero r;
    r.q_pa = q;
    r.cl = cl;
    r.cd = cd;
    r.l_over_d = cl / cd;
    r.weight_n = w;
    r.lift_n = w * std::cos(gamma);
    r.drag_n = q * s * cd;
    r.drag_parasite_n = q * s * af.cd0;
    r.drag_induced_n = q * s * cd_i;
    r.thrust_needed_n = q * s * cd + w * std::sin(gamma);
    r.gamma_deg = gamma * RAD_TO_DEG;
    r.alpha_deg = (cl / a) * RAD_TO_DEG + af.alpha_l0_deg;
    r.stall = cl > af.cl_max;
    r.aspect_ratio = ar;
    r.v_stall_ms = std::sqrt(2 * w / (rho * s * af.cl_max));
    return r;
}

std::vector<std::string> CruiseRecord::warnings() const {
    if (!hold_reason.empty()) return {hold_reason};
    std::vector<std::string> w;
    if (warn.near_stall) w.push_back("near stall (below 1.2x stall speed)");
    if (warn.prop_outside_j_range) w.push_back("propeller outside measured J range");
    if (warn.motor_over_current) w.push_back("motor over-current");
    if (warn.esc_over_current) w.push_back("ESC over-current");
    if (warn.pack_over_current) w.push_back("pack over-current");
    if (warn.tip_speed) w.push_back("propeller tip speed");
    if (warn.flying_backwards) w.push_back("flying backwards over the ground");
    return w;
}

LiveCruise::LiveCruise(const nlohmann::json& spec, std::size_t history)
    : history_len(history), spec_(spec), af_spec_(airframe_from_json(spec.at("airframe"))) {
    controls.cd0 = af_spec_.cd0;
    controls.oswald_e = af_spec_.oswald_e;
    reset();
}

void LiveCruise::reset() {
    auto v = build_vehicle(spec_);
    if (!v->propeller_table) throw std::invalid_argument("LiveCruise: spec has no propeller_table block");
    pt_ = std::make_unique<Powertrain>(*v->pack, *v->inverter, *v->motor, v->propeller_table.get());
    vehicle_ = std::move(v);
    full_wh = pack().energy_wh();

    t = 0.0;
    distance_m = 0.0;
    status = "CRUISING";
    reason.clear();
    last.reset();
    history.clear();
}

Airframe LiveCruise::airframe() const {
    Airframe af = af_spec_;
    af.cd0 = controls.cd0;
    af.oswald_e = controls.oswald_e;
    return af;
}

double LiveCruise::total_mass() const {
    return af_spec_.dry_mass_kg + controls.payload_kg + pack().mass_kg();
}

SolveAt LiveCruise::solve_at(double v, double rho, double climb_ms) {
    SolveAt r;
    r.aero = cruise(total_mass(), v, rho, airframe(), climb_ms);
    if (r.aero.stall) {
        r.reason = strf("stall: CL %.2f above cl_max at %.1f m/s (stall speed %.1f m/s)", r.aero.cl, v,
                        r.aero.v_stall_ms);
        return r;
    }
    prop().v_air = v;
    double duty = 0.0;
    bool unreachable = false;
    try {
        duty = pt_->duty_for_thrust(r.aero.thrust_needed_n, rho);
    } catch (const ThrustUnreachable&) {
        unreachable = true;
    } catch (const NotConverged&) {
        unreachable = true;
    }
    if (unreachable) {
        const double ceiling = pt_->solve_loaded(1.0, rho).thrust;
        r.reason = strf("thrust unreachable: %.2f N needed, %.2f N at full throttle at %.1f m/s",
                        r.aero.thrust_needed_n, ceiling, v);
        return r;
    }
    r.point = pt_->solve_loaded(duty, rho);
    r.point->duty = duty;
    return r;
}

Sweep LiveCruise::sweep_power(int n) {
    if (n == 1) throw std::domain_error("sweep_power: n = 1 (Python: ZeroDivisionError)");
    const CruiseControls& c = controls;
    const double rho = air_density(c.altitude_m, c.temp_c);
    Sweep out;
    out.v_stall_ms = cruise(total_mass(), 10.0, rho, airframe()).v_stall_ms;
    const double keep = prop().v_air;
    for (int i = 0; i < n; ++i) {
        const double v = out.v_stall_ms * (1.05 + 1.45 * i / (n - 1));
        const SolveAt s = solve_at(v, rho, c.climb_ms);
        SweepPoint pt;
        pt.v = v;
        if (s.point) pt.p_pack_in = s.point->p_pack_in;
        pt.p_drag = s.aero.drag_n * v;
        out.points.push_back(pt);
    }
    prop().v_air = keep;
    return out;
}

const CruiseRecord* LiveCruise::step(double dt) {
    if (status == "LANDED") return last ? &*last : nullptr;
    const CruiseControls& c = controls;
    const double rho = air_density(c.altitude_m, c.temp_c);
    const double v = std::max(1.0, c.airspeed_ms);
    const SolveAt s = solve_at(v, rho, c.climb_ms);
    const Aero& aero = s.aero;
    if (!s.point) {
        status = "CANNOT HOLD";
        reason = s.reason;
        CruiseRecord rec = last ? *last : CruiseRecord();
        static_cast<Aero&>(rec) = aero;
        rec.t = t;
        rec.airspeed_ms = v;
        rec.hold_reason = s.reason;
        last = std::move(rec);
        t += dt;
        return &*last;
    }
    const Point& p = *s.point;
    status = "CRUISING";
    reason.clear();
    const double gs = v * std::cos(aero.gamma_deg * DEG_TO_RAD) - c.headwind_ms;
    // bug kept from Python: at zero thrust (idle descent) p_pack_in is 0 and eta_overall and
    // endurance_left_s divide by it, so Python's step() dies with ZeroDivisionError. Same here.
    if (p.p_pack_in == 0.0)
        throw std::domain_error("LiveCruise::step: p_pack_in is 0 (Python: ZeroDivisionError)");
    const double i_pack = p.i_dc;
    const double soc = pack().soc();
    // simplification: energy left ~ SOC, ignores the OCV curve shape
    const double wh_left = full_wh * soc;

    CruiseRecord rec;
    static_cast<Aero&>(rec) = aero;
    rec.t = t;
    rec.rho = rho;
    rec.airspeed_ms = v;
    rec.ground_speed_ms = gs;
    rec.duty = p.duty;
    rec.rpm = p.rpm;
    rec.thrust_n = p.thrust;
    rec.advance_ratio = p.advance_ratio;
    rec.j_in_data = p.j_in_data;
    rec.eta_prop = p.eta_prop;
    rec.tip_speed = p.tip_speed;
    rec.u_dc = p.u_dc;
    rec.i_pack = i_pack;
    rec.i_phase = p.i_ac;
    rec.soc = soc;
    rec.cell_temp_c = pack().temperature(i_pack, c.temp_c);
    rec.p_pack_in = p.p_pack_in;
    rec.p_pack_loss = p.p_pack_loss;
    rec.p_esc_loss = p.p_inverter_loss;
    rec.p_motor_loss = p.p_motor_loss;
    rec.p_shaft = p.p_mech;
    rec.p_useful = aero.thrust_needed_n * v;
    rec.eta_total = p.eta_total;
    rec.eta_overall = aero.thrust_needed_n * v / p.p_pack_in;
    // simplification: at the present consumption, same caveat as the multirotor endurance
    rec.endurance_left_s = wh_left / p.p_pack_in * 3600.0;
    if (gs > 0) rec.range_left_km = wh_left / p.p_pack_in * gs * 3.6;
    rec.distance_km = distance_m / 1000.0;
    rec.mass_kg = total_mass();
    rec.warn.near_stall = v < 1.2 * aero.v_stall_ms;
    rec.warn.prop_outside_j_range = !p.j_in_data;
    rec.warn.motor_over_current = p.motor_over_current;
    rec.warn.esc_over_current = p.inverter_over_current;
    rec.warn.pack_over_current = pack().over_current(i_pack);
    rec.warn.tip_speed = p.over_tip_speed;
    rec.warn.flying_backwards = gs <= 0;

    pack().discharge(i_pack, dt);
    distance_m += std::max(0.0, gs) * dt;
    t += dt;
    last = rec;
    history.push_back({rec.t, rec.soc, rec.u_dc, rec.i_pack, rec.airspeed_ms, rec.duty, rec.alpha_deg, rec.p_pack_in});
    if (history_len > 0 && history.size() > history_len) history.pop_front();
    if (pack().is_empty()) {
        status = "LANDED";
        reason = "Pack empty";
    }
    return &*last;
}

VehicleSummary LiveCruise::vehicle_summary() const {
    VehicleSummary s;
    s.title = spec_title(spec_);
    s.pack = pack_description(spec_);
    s.pack_mass_kg = pack().mass_kg();
    s.energy_wh = full_wh;
    s.motor = vehicle_->motor->name;
    s.propeller = vehicle_->propeller_table->name;
    s.tip_speed_max = vehicle_->propeller_table->tip_speed_max;
    s.j_max = vehicle_->propeller_table->j_max;
    s.airframe = af_spec_;
    return s;
}

}  // namespace aether

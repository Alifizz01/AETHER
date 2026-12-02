#include "aether/vtol.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

#include "aether/numeric.hpp"

namespace aether {

namespace {
const double RAD_TO_DEG = 180.0 / PI;   // math.degrees
}  // namespace

const char* phase_name(FlightPhase p) {
    switch (p) {
        case FlightPhase::Ground: return "GROUND";
        case FlightPhase::Climb: return "CLIMB";
        case FlightPhase::Transition: return "TRANSITION";
        case FlightPhase::Cruise: return "CRUISE";
        case FlightPhase::BackTransition: return "BACK-TRANSITION";
        case FlightPhase::Descent: return "DESCENT";
        case FlightPhase::Landed: return "LANDED";
    }
    return "";
}

double& PhaseTotals::operator[](FlightPhase p) {
    switch (p) {
        case FlightPhase::Climb: return climb;
        case FlightPhase::Transition: return transition;
        case FlightPhase::Cruise: return cruise;
        case FlightPhase::BackTransition: return back_transition;
        case FlightPhase::Descent: return descent;
        default: throw std::out_of_range("PhaseTotals: only flown phases are booked");
    }
}

std::vector<std::string> VtolRecord::warnings() const {
    std::vector<std::string> w;
    if (warn.pack_over_current) w.push_back("pack over-current");
    if (warn.lift_motor_over_current) w.push_back("lift motor over-current");
    if (warn.cruise_motor_over_current) w.push_back("cruise motor over-current");
    if (warn.cruise_prop_outside_j) w.push_back("cruise prop outside measured J range");
    return w;
}

LiveVTOL::LiveVTOL(const nlohmann::json& spec, std::size_t history)
    : history_len(history), spec_(spec), af_spec_(airframe_from_json(spec.at("airframe"))) {
    af_ = af_spec_;
    af_.cd0 = af_.cd0 + af_.cd0_lift_system;
    reset();
}

void LiveVTOL::reset() {
    auto veh = build_vehicle(spec_);
    if (!veh->propeller) throw std::invalid_argument("LiveVTOL: spec has no propeller block");
    if (!veh->propeller_table) throw std::invalid_argument("LiveVTOL: spec has no propeller_table block");
    auto lift_bus = std::make_unique<RotorShare>(*veh->pack, 4);
    auto cruise_bus = std::make_unique<RotorShare>(*veh->pack, 1);
    lift_ = std::make_unique<Powertrain>(*lift_bus, *veh->inverter, *veh->motor, veh->propeller.get());
    fwd_ = std::make_unique<Powertrain>(*cruise_bus, *veh->inverter, *veh->motor, veh->propeller_table.get());
    lift_bus_ = std::move(lift_bus);
    cruise_bus_ = std::move(cruise_bus);
    vehicle_ = std::move(veh);

    t = 0.0;
    phase = FlightPhase::Ground;
    status = "GROUND";
    reason.clear();
    alt = 0.0;
    v = 0.0;
    x = 0.0;
    energy = PhaseTotals();
    seconds = PhaseTotals();
    last.reset();
    history.clear();
}

void LiveVTOL::launch() {
    if (phase == FlightPhase::Ground || phase == FlightPhase::Landed) {
        if (phase == FlightPhase::Landed) reset();
        phase = FlightPhase::Climb;
        status = "CLIMB";
    }
}

double LiveVTOL::mass() const {
    return af_spec_.dry_mass_kg + controls.payload_kg + pack().mass_kg();
}

// ------------------------------------------------------------- the two chains, one bus
std::pair<std::optional<Point>, std::optional<Point>> LiveVTOL::solve(double rotor_thrust_total,
                                                                      double fwd_thrust, double rho) {
    double i_lift = 0.0, i_fwd = 0.0;
    std::optional<Point> lp, fp;
    for (int k = 0; k < 6; ++k) {
        lift_bus_->i_other = i_fwd;
        cruise_bus_->i_other = 4 * i_lift;
        lp.reset();
        if (rotor_thrust_total > 1e-6) {
            const double d = lift_->duty_for_thrust(rotor_thrust_total / 4, rho);
            lp = lift_->solve_loaded(d, rho);
            lp->duty = d;
        }
        fp.reset();
        if (fwd_thrust > 1e-6) {
            const double d = fwd_->duty_for_thrust(fwd_thrust, rho);
            fp = fwd_->solve_loaded(d, rho);
            fp->duty = d;
        }
        const double new_l = lp ? lp->i_dc : 0.0;
        const double new_f = fp ? fp->i_dc : 0.0;
        if (std::fabs(new_l - i_lift) < 1e-3 && std::fabs(new_f - i_fwd) < 1e-3) break;
        i_lift = new_l;
        i_fwd = new_f;
    }
    lift_bus_->i_other = cruise_bus_->i_other = 0.0;
    return {lp, fp};
}

// ------------------------------------------------------------------------- stepping
const VtolRecord* LiveVTOL::step(double dt) {
    if (phase == FlightPhase::Ground || phase == FlightPhase::Landed) return last ? &*last : nullptr;
    double left = dt;
    while (left > 1e-9 && phase != FlightPhase::Ground && phase != FlightPhase::Landed) {
        const bool in_transition = phase == FlightPhase::Transition || phase == FlightPhase::BackTransition;
        double h = std::min(left, in_transition ? 0.25 : 5.0);
        const char* what = nullptr;
        std::string msg;
        try {
            h = substep(h);
        } catch (const ThrustUnreachable& e) {
            what = "x";
            msg = e.what();
        } catch (const NotConverged& e) {
            what = "x";
            msg = e.what();
        }
        if (what) {
            status = "FAILED";
            reason = std::string(phase_name(phase)) + ": " + msg;
            phase = FlightPhase::Landed;
            break;
        }
        left -= h;
        if (in_transition) break;
    }
    return last ? &*last : nullptr;
}

double LiveVTOL::substep(double dt) {
    const VtolControls& c = controls;
    const Airframe& af = af_;
    const double rho = air_density(alt, c.temp_c);
    const double m = mass();
    const double w = m * G;
    const FlightPhase ph = phase;
    double a = 0.0;
    double wing_lift = 0.0, drag = 0.0;
    std::optional<double> alpha;
    std::optional<Point> lp, fp;

    if (ph == FlightPhase::Climb || ph == FlightPhase::Descent) {
        const double vz = ph == FlightPhase::Climb ? c.climb_ms : -c.descent_ms;
        const double target = ph == FlightPhase::Climb ? c.altitude_m : 0.0;
        if (vz != 0.0) dt = std::min(dt, std::fabs(target - alt) / std::fabs(vz));
        std::tie(lp, fp) = solve(w, 0.0, rho);
        alt += vz * dt;
        if (std::fabs(alt - target) < 1e-6) {
            alt = target;
            phase = ph == FlightPhase::Climb ? FlightPhase::Transition : FlightPhase::Landed;
        }
    } else if (ph == FlightPhase::Cruise) {
        const double vc = c.cruise_speed_ms;
        const Aero aero = cruise(m, vc, rho, af);
        const double gs = vc - c.headwind_ms;
        if (gs <= 0) throw ThrustUnreachable("headwind at or above cruise speed: no progress over the ground");
        dt = std::min(dt, std::max(0.0, c.cruise_km * 1000 - x) / gs);
        prop().v_air = vc;
        std::tie(lp, fp) = solve(0.0, aero.thrust_needed_n, rho);
        v = vc;
        x = x + gs * dt;
        wing_lift = aero.lift_n;
        alpha = aero.alpha_deg;
        drag = aero.drag_n;
        if (x >= c.cruise_km * 1000 - 1e-6) phase = FlightPhase::BackTransition;
    } else {                                                   // the two transitions
        const double vv = std::max(v, 0.1);
        const double q = 0.5 * rho * vv * vv;
        const double ar = af.span_m * af.span_m / af.wing_area_m2;
        const double cl = std::min(c.transition_cl, w / (q * af.wing_area_m2));
        wing_lift = q * af.wing_area_m2 * cl;
        drag = q * af.wing_area_m2 * (af.cd0 + cl * cl / (PI * af.oswald_e * ar));
        alpha = (cl / (2 * PI / (1 + 2 / (af.oswald_e * ar)))) * RAD_TO_DEG + af.alpha_l0_deg;
        prop().v_air = vv;
        if (ph == FlightPhase::Transition) {
            a = c.transition_accel_ms2;
            std::tie(lp, fp) = solve(std::max(0.0, w - wing_lift), drag + m * a, rho);
        } else {
            a = -c.back_decel_ms2;
            const double brake = std::max(0.0, m * -a - drag);   // what drag does not already give
            if (brake == 0.0) a = -drag / m;                       // drag alone slows it faster than asked
            std::tie(lp, fp) = solve(std::hypot(std::max(0.0, w - wing_lift), brake), 0.0, rho);
        }
        v = std::max(0.0, vv + a * dt);
        const double v_end = std::max(std::sqrt(2 * w / (rho * af.wing_area_m2 * c.transition_cl)),
                                      1.2 * cruise(m, 10.0, rho, af).v_stall_ms);
        if (ph == FlightPhase::Transition && v >= std::min(v_end, c.cruise_speed_ms) && wing_lift >= w - 1e-6)
            phase = FlightPhase::Cruise;
        if (ph == FlightPhase::Transition && v >= c.cruise_speed_ms && wing_lift < w - 1e-6)
            throw ThrustUnreachable("cruise speed too low for the wing to carry the weight at transition_cl");
        if (ph == FlightPhase::BackTransition && v < 0.5) {
            v = 0.0;
            phase = FlightPhase::Descent;
        }
    }

    const double i_lift = lp ? 4 * lp->i_dc : 0.0;
    const double i_fwd = fp ? fp->i_dc : 0.0;
    const double i_pack = i_lift + i_fwd;
    const double p_lift = lp ? 4 * lp->p_pack_in : 0.0;
    const double p_fwd = fp ? fp->p_pack_in : 0.0;
    const double u = lp ? lp->u_dc : (fp ? fp->u_dc : pack().terminal_voltage(0.0));
    energy[ph] += (p_lift + p_fwd) * dt / 3600.0;
    seconds[ph] += dt;
    pack().discharge(i_pack, dt);
    t += dt;
    status = phase_name(phase);

    VtolRecord rec;
    rec.t = t;
    rec.phase = ph;
    rec.altitude_m = alt;
    rec.airspeed_ms = v;
    rec.accel_ms2 = a;
    rec.cruise_done_km = x / 1000.0;
    rec.rho = rho;
    rec.mass_kg = m;
    rec.weight_n = w;
    rec.wing_lift_n = wing_lift;
    rec.rotor_lift_n = ph != FlightPhase::Cruise ? std::max(0.0, w - wing_lift) : 0.0;
    rec.rotor_thrust_n = lp ? 4 * lp->thrust : 0.0;
    rec.drag_n = drag;
    rec.alpha_deg = alpha;
    rec.duty_lift = lp ? lp->duty : 0.0;
    rec.rpm_lift = lp ? lp->rpm : 0.0;
    rec.duty_fwd = fp ? fp->duty : 0.0;
    rec.rpm_fwd = fp ? fp->rpm : 0.0;
    rec.thrust_fwd_n = fp ? fp->thrust : 0.0;
    rec.i_lift = i_lift;
    rec.i_fwd = i_fwd;
    rec.i_pack = i_pack;
    rec.u_dc = u;
    rec.soc = pack().soc();
    rec.p_lift = p_lift;
    rec.p_fwd = p_fwd;
    rec.p_pack_in = p_lift + p_fwd;
    rec.p_climb_ideal = ph == FlightPhase::Climb ? w * c.climb_ms : 0.0;
    rec.energy_wh = energy;
    rec.seconds = seconds;
    rec.warn.pack_over_current = pack().over_current(i_pack);
    rec.warn.lift_motor_over_current = lp && lp->motor_over_current;
    rec.warn.cruise_motor_over_current = fp && fp->motor_over_current;
    rec.warn.cruise_prop_outside_j = fp && !fp->j_in_data;
    last = rec;
    history.push_back({rec.t, rec.soc, rec.u_dc, rec.i_pack, rec.p_lift, rec.p_fwd, rec.altitude_m, rec.airspeed_ms});
    if (history_len > 0 && history.size() > history_len) history.pop_front();
    if (pack().is_empty() && phase != FlightPhase::Landed) {
        status = "FAILED";
        reason = std::string("pack empty during ") + phase_name(ph);
        phase = FlightPhase::Landed;
    }
    return dt;
}

VehicleSummary LiveVTOL::vehicle_summary() const {
    VehicleSummary s;
    s.title = spec_title(spec_);
    s.pack = pack_description(spec_);
    s.pack_mass_kg = pack().mass_kg();
    s.energy_wh = pack().energy_wh();
    s.motor = vehicle_->motor->name;
    s.propeller = vehicle_->propeller->name;
    s.cruise_propeller = vehicle_->propeller_table->name;
    s.tip_speed_max = vehicle_->propeller->tip_speed_max;
    s.j_max = vehicle_->propeller_table->j_max;
    s.rotors = 4;
    s.airframe = af_spec_;
    return s;
}

}  // namespace aether

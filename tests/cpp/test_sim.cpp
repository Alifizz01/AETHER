// Golden test: the C++ sim layer must reproduce the numbers the Python sim layer wrote to
// tests/golden/sim.json (made by tests/golden/dump_sim.py).
//
// Every scripted run in the golden file is a list of ops (step, set, reset, launch, sweep, ...) with
// what Python returned for each, record by record, field by field. This test replays the same ops
// through the C++ classes and compares every number with  |a - b| <= 1e-9 + 1e-6 * max(|a|, |b|).
// Booleans, strings (status, reason, phase, warnings) and null must match exactly. Plain main(),
// no framework, exit code 1 on any failure.
//
//   test_sim                 the golden check, golden file = AETHER_GOLDEN_JSON
//   test_sim <file.json>     the golden check against another file (used to show the test can fail)
//   test_sim --bench         mean wall time of one step() per Live class, no checking
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/fixedwing.hpp"
#include "aether/flight.hpp"
#include "aether/mission.hpp"
#include "aether/simulator.hpp"
#include "aether/vtol.hpp"

using json = nlohmann::json;
using namespace aether;

#ifndef AETHER_GOLDEN_JSON
#error "AETHER_GOLDEN_JSON must be defined by CMake"
#endif
#ifndef AETHER_MISSIONS_DIR
#error "AETHER_MISSIONS_DIR must be defined by CMake"
#endif

namespace {

long g_compared = 0;
long g_failed = 0;
double g_max_rel = 0.0;          // largest |a - b| / max(|a|, |b|) seen where max(|a|, |b|) > 1e-9
std::string g_max_rel_path;
std::map<std::string, long> g_per_class;

void fail(const std::string& path, const std::string& msg) {
    ++g_failed;
    if (g_failed <= 40) std::printf("FAIL %s: %s\n", path.c_str(), msg.c_str());
}

// numbers arrive as JSON numbers, or as "inf" / "-inf" / "nan" strings
bool as_double(const json& j, double& v) {
    if (j.is_number()) { v = j.get<double>(); return true; }
    if (j.is_string()) {
        const std::string s = j.get<std::string>();
        if (s == "inf") { v = INFINITY; return true; }
        if (s == "-inf") { v = -INFINITY; return true; }
        if (s == "nan") { v = NAN; return true; }
    }
    return false;
}
double D(const json& j) {
    double v = 0.0;
    if (!as_double(j, v)) throw std::runtime_error("not a number in golden file: " + j.dump());
    return v;
}

bool close(double a, double b) {
    if (std::isnan(a) || std::isnan(b)) return std::isnan(a) && std::isnan(b);
    if (std::isinf(a) || std::isinf(b)) return a == b;
    return std::fabs(a - b) <= 1e-9 + 1e-6 * std::fmax(std::fabs(a), std::fabs(b));
}

// recursive compare of the expected (golden) tree against what the C++ produced.
// lax: the C++ object may hold more keys than the golden one (a CANNOT HOLD record that has no
// predecessor: Python simply lacks those keys, the C++ struct holds zeros there).
void cmp(const json& exp, const json& act, const std::string& path, bool lax = false) {
    if (exp.is_object()) {
        if (!act.is_object()) { ++g_compared; fail(path, "expected an object"); return; }
        for (auto it = exp.begin(); it != exp.end(); ++it) {
            if (!act.contains(it.key())) { ++g_compared; fail(path + "/" + it.key(), "missing in C++ result"); continue; }
            cmp(it.value(), act.at(it.key()), path + "/" + it.key(), lax);
        }
        if (!lax)
            for (auto it = act.begin(); it != act.end(); ++it)
                if (!exp.contains(it.key())) { ++g_compared; fail(path + "/" + it.key(), "extra key in C++ result"); }
        return;
    }
    if (exp.is_array()) {
        if (!act.is_array() || act.size() != exp.size()) { ++g_compared; fail(path, "array size differs"); return; }
        for (std::size_t i = 0; i < exp.size(); ++i) cmp(exp[i], act[i], path + "[" + std::to_string(i) + "]", lax);
        return;
    }
    ++g_compared;
    if (exp.is_null()) { if (!act.is_null()) fail(path, "expected null"); return; }
    if (exp.is_boolean()) {
        if (!act.is_boolean() || act.get<bool>() != exp.get<bool>()) fail(path, "bool differs");
        return;
    }
    double e = 0.0, a = 0.0;
    if (as_double(exp, e)) {
        if (!as_double(act, a)) { fail(path, "expected a number"); return; }
        if (!close(e, a)) fail(path, "expected " + std::to_string(e) + " got " + std::to_string(a));
        const double m = std::fmax(std::fabs(e), std::fabs(a));
        if (std::isfinite(e) && std::isfinite(a) && m > 1e-9 && std::fabs(e - a) / m > g_max_rel) {
            g_max_rel = std::fabs(e - a) / m;
            g_max_rel_path = path;
        }
        return;
    }
    if (exp.is_string()) {
        if (!act.is_string() || act.get<std::string>() != exp.get<std::string>()) fail(path, "string differs");
        return;
    }
    fail(path, "unhandled json type");
}

// ------------------------------------------------------------------ C++ structs to json
json num(double v) {
    if (std::isnan(v)) return "nan";
    if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
    return v;
}
json opt(const std::optional<double>& v) { return v ? num(*v) : json(nullptr); }

#define NUM(o, r, f) (o)[#f] = num((r).f)

json strings(const std::vector<std::string>& v) { return json(v); }

json point_json(const Point& p) {
    json o;
    NUM(o, p, duty); NUM(o, p, rpm); o["iterations"] = p.iterations;
    NUM(o, p, u_dc); NUM(o, p, i_dc); NUM(o, p, u_ac); NUM(o, p, i_ac);
    NUM(o, p, torque); NUM(o, p, omega); NUM(o, p, p_mech);
    NUM(o, p, p_pack_in); NUM(o, p, p_pack_loss); NUM(o, p, p_inverter_loss); NUM(o, p, p_motor_loss);
    NUM(o, p, eta_inverter); NUM(o, p, eta_motor); NUM(o, p, eta_total);
    o["motor_over_current"] = p.motor_over_current;
    o["inverter_over_current"] = p.inverter_over_current;
    NUM(o, p, rho); NUM(o, p, thrust); NUM(o, p, prop_torque); NUM(o, p, prop_power);
    NUM(o, p, tip_speed); NUM(o, p, figure_of_merit);
    o["over_tip_speed"] = p.over_tip_speed;
    NUM(o, p, torque_residual);
    if (p.has_forward_flight) {              // Python adds these three only for a PropellerTable
        NUM(o, p, advance_ratio);
        o["j_in_data"] = p.j_in_data;
        NUM(o, p, eta_prop);
    }
    return o;
}

json step_json(const StepRecord& r) {
    json o = point_json(r);
    NUM(o, r, t); o["phase"] = r.phase; NUM(o, r, thrust_demand); NUM(o, r, soc);
    return o;
}

json summary_json(const MissionSummary& s) {
    json o;
    NUM(o, s, endurance_s);
    o["stopped_because"] = s.stopped_because.empty() ? json(nullptr) : json(s.stopped_because);
    NUM(o, s, energy_wh); NUM(o, s, min_cell_v); NUM(o, s, soc_at_end); NUM(o, s, duty_at_end);
    NUM(o, s, mean_eta);
    o["steps"] = s.steps;
    return o;
}

void sk_json(json& o, const StationKeeping& r) {
    NUM(o, r, weight_n); NUM(o, r, drag_n); NUM(o, r, total_thrust_n); NUM(o, r, thrust_per_rotor_n);
    NUM(o, r, tilt_deg);
}
json sk_json(const StationKeeping& r) { json o; sk_json(o, r); return o; }

json flight_json(const FlightRecord& r) {
    json o;
    sk_json(o, r);
    NUM(o, r, t); NUM(o, r, rho); NUM(o, r, wind_ms); NUM(o, r, duty); NUM(o, r, rpm);
    NUM(o, r, thrust_per_rotor_actual_n); NUM(o, r, ceiling_per_rotor_n); NUM(o, r, headroom);
    NUM(o, r, u_dc); NUM(o, r, i_pack); NUM(o, r, i_phase); NUM(o, r, soc); NUM(o, r, cell_temp_c);
    NUM(o, r, p_pack_in); NUM(o, r, p_pack_loss); NUM(o, r, p_esc_loss); NUM(o, r, p_motor_loss);
    NUM(o, r, p_shaft); NUM(o, r, eta_total); NUM(o, r, tip_speed); NUM(o, r, figure_of_merit);
    NUM(o, r, endurance_left_s); NUM(o, r, mass_kg);
    o["warnings"] = strings(r.warnings());
    return o;
}

json aero_json(const Aero& r) {
    json o;
    NUM(o, r, q_pa); NUM(o, r, cl); NUM(o, r, cd); NUM(o, r, l_over_d); NUM(o, r, weight_n);
    NUM(o, r, lift_n); NUM(o, r, drag_n); NUM(o, r, drag_parasite_n); NUM(o, r, drag_induced_n);
    NUM(o, r, thrust_needed_n); NUM(o, r, gamma_deg); NUM(o, r, alpha_deg);
    o["stall"] = r.stall;
    NUM(o, r, aspect_ratio); NUM(o, r, v_stall_ms);
    return o;
}

json cruise_json(const CruiseRecord& r) {
    json o = aero_json(r);
    NUM(o, r, t); NUM(o, r, rho); NUM(o, r, airspeed_ms); NUM(o, r, ground_speed_ms); NUM(o, r, duty);
    NUM(o, r, rpm); NUM(o, r, thrust_n); NUM(o, r, advance_ratio);
    o["j_in_data"] = r.j_in_data;
    NUM(o, r, eta_prop); NUM(o, r, tip_speed); NUM(o, r, u_dc); NUM(o, r, i_pack); NUM(o, r, i_phase);
    NUM(o, r, soc); NUM(o, r, cell_temp_c); NUM(o, r, p_pack_in); NUM(o, r, p_pack_loss);
    NUM(o, r, p_esc_loss); NUM(o, r, p_motor_loss); NUM(o, r, p_shaft); NUM(o, r, p_useful);
    NUM(o, r, eta_total); NUM(o, r, eta_overall); NUM(o, r, endurance_left_s);
    o["range_left_km"] = opt(r.range_left_km);
    NUM(o, r, distance_km); NUM(o, r, mass_kg);
    o["warnings"] = strings(r.warnings());
    return o;
}

json totals_json(const PhaseTotals& p) {
    json o;
    o["CLIMB"] = num(p.climb); o["TRANSITION"] = num(p.transition); o["CRUISE"] = num(p.cruise);
    o["BACK-TRANSITION"] = num(p.back_transition); o["DESCENT"] = num(p.descent);
    return o;
}

json vtol_json(const VtolRecord& r) {
    json o;
    NUM(o, r, t); o["phase"] = phase_name(r.phase);
    NUM(o, r, altitude_m); NUM(o, r, airspeed_ms); NUM(o, r, accel_ms2); NUM(o, r, cruise_done_km);
    NUM(o, r, rho); NUM(o, r, mass_kg); NUM(o, r, weight_n); NUM(o, r, wing_lift_n); NUM(o, r, rotor_lift_n);
    NUM(o, r, rotor_thrust_n); NUM(o, r, drag_n);
    o["alpha_deg"] = opt(r.alpha_deg);
    NUM(o, r, duty_lift); NUM(o, r, rpm_lift); NUM(o, r, duty_fwd); NUM(o, r, rpm_fwd);
    NUM(o, r, thrust_fwd_n); NUM(o, r, i_lift); NUM(o, r, i_fwd); NUM(o, r, i_pack); NUM(o, r, u_dc);
    NUM(o, r, soc); NUM(o, r, p_lift); NUM(o, r, p_fwd); NUM(o, r, p_pack_in); NUM(o, r, p_climb_ideal);
    o["energy_wh"] = totals_json(r.energy_wh);
    o["seconds"] = totals_json(r.seconds);
    o["warnings"] = strings(r.warnings());
    return o;
}

json flight_controls_json(const FlightControls& c) {
    json o;
    NUM(o, c, dry_mass_kg); NUM(o, c, payload_kg); NUM(o, c, wind_ms);
    o["wind_from"] = c.wind_from == WindFrom::Left ? "left" : "right";
    NUM(o, c, gust); NUM(o, c, altitude_m); NUM(o, c, temp_c); NUM(o, c, cda_m2); NUM(o, c, speed);
    return o;
}
json cruise_controls_json(const CruiseControls& c) {
    json o;
    NUM(o, c, airspeed_ms); NUM(o, c, climb_ms); NUM(o, c, payload_kg); NUM(o, c, headwind_ms);
    NUM(o, c, altitude_m); NUM(o, c, temp_c); NUM(o, c, cd0); NUM(o, c, oswald_e); NUM(o, c, speed);
    return o;
}
json vtol_controls_json(const VtolControls& c) {
    json o;
    NUM(o, c, altitude_m); NUM(o, c, cruise_speed_ms); NUM(o, c, cruise_km); NUM(o, c, climb_ms);
    NUM(o, c, descent_ms); NUM(o, c, transition_cl); NUM(o, c, transition_accel_ms2);
    NUM(o, c, back_decel_ms2); NUM(o, c, payload_kg); NUM(o, c, headwind_ms); NUM(o, c, temp_c);
    NUM(o, c, speed);
    return o;
}

// set_controls(**kw) of Python: the kwargs of an op go into the struct by name
void set_flight(FlightControls& c, const json& kw) {
    for (auto it = kw.begin(); it != kw.end(); ++it) {
        const std::string& k = it.key();
        if (k == "wind_from") {
            const std::string s = it.value().get<std::string>();
            if (s != "left" && s != "right") throw std::runtime_error("wind_from " + s);
            c.wind_from = s == "left" ? WindFrom::Left : WindFrom::Right;
        }
        else if (k == "dry_mass_kg") c.dry_mass_kg = D(it.value());
        else if (k == "payload_kg") c.payload_kg = D(it.value());
        else if (k == "wind_ms") c.wind_ms = D(it.value());
        else if (k == "gust") c.gust = D(it.value());
        else if (k == "altitude_m") c.altitude_m = D(it.value());
        else if (k == "temp_c") c.temp_c = D(it.value());
        else if (k == "cda_m2") c.cda_m2 = D(it.value());
        else if (k == "speed") c.speed = D(it.value());
        else throw std::runtime_error("unknown flight control " + k);
    }
}
void set_cruise(CruiseControls& c, const json& kw) {
    for (auto it = kw.begin(); it != kw.end(); ++it) {
        const std::string& k = it.key();
        const double v = D(it.value());
        if (k == "airspeed_ms") c.airspeed_ms = v;
        else if (k == "climb_ms") c.climb_ms = v;
        else if (k == "payload_kg") c.payload_kg = v;
        else if (k == "headwind_ms") c.headwind_ms = v;
        else if (k == "altitude_m") c.altitude_m = v;
        else if (k == "temp_c") c.temp_c = v;
        else if (k == "cd0") c.cd0 = v;
        else if (k == "oswald_e") c.oswald_e = v;
        else if (k == "speed") c.speed = v;
        else throw std::runtime_error("unknown cruise control " + k);
    }
}
void set_vtol(VtolControls& c, const json& kw) {
    for (auto it = kw.begin(); it != kw.end(); ++it) {
        const std::string& k = it.key();
        const double v = D(it.value());
        if (k == "altitude_m") c.altitude_m = v;
        else if (k == "cruise_speed_ms") c.cruise_speed_ms = v;
        else if (k == "cruise_km") c.cruise_km = v;
        else if (k == "climb_ms") c.climb_ms = v;
        else if (k == "descent_ms") c.descent_ms = v;
        else if (k == "transition_cl") c.transition_cl = v;
        else if (k == "transition_accel_ms2") c.transition_accel_ms2 = v;
        else if (k == "back_decel_ms2") c.back_decel_ms2 = v;
        else if (k == "payload_kg") c.payload_kg = v;
        else if (k == "headwind_ms") c.headwind_ms = v;
        else if (k == "temp_c") c.temp_c = v;
        else if (k == "speed") c.speed = v;
        else throw std::runtime_error("unknown vtol control " + k);
    }
}

// ------------------------------------------------------------------ replaying a run
json read_json(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    return json::parse(in);
}
json mission_spec(const std::string& file) { return read_json(std::string(AETHER_MISSIONS_DIR) + "/" + file); }
json run_spec(const json& run) {
    return run.contains("spec") ? run.at("spec") : mission_spec(run.at("spec_file").get<std::string>());
}

// compare one op: the golden op without its inputs against what the C++ produced for it
void compare_op(const json& op, const json& act, const std::string& path, bool lax = false) {
    json exp = op;
    for (const char* k : {"op", "dt", "kwargs", "n", "v", "rho", "climb_ms"}) exp.erase(k);
    cmp(exp, act, path, lax);
}

json flight_hist(const std::deque<FlightHistoryRow>& h) {
    json a = json::array();
    for (const auto& r : h) {
        json o;
        NUM(o, r, t); NUM(o, r, soc); NUM(o, r, u_dc); NUM(o, r, i_pack); NUM(o, r, tilt_deg);
        NUM(o, r, duty); NUM(o, r, wind_ms); NUM(o, r, p_pack_in);
        a.push_back(o);
    }
    return a;
}
json cruise_hist(const std::deque<CruiseHistoryRow>& h) {
    json a = json::array();
    for (const auto& r : h) {
        json o;
        NUM(o, r, t); NUM(o, r, soc); NUM(o, r, u_dc); NUM(o, r, i_pack); NUM(o, r, airspeed_ms);
        NUM(o, r, duty); NUM(o, r, alpha_deg); NUM(o, r, p_pack_in);
        a.push_back(o);
    }
    return a;
}
json vtol_hist(const std::deque<VtolHistoryRow>& h) {
    json a = json::array();
    for (const auto& r : h) {
        json o;
        NUM(o, r, t); NUM(o, r, soc); NUM(o, r, u_dc); NUM(o, r, i_pack); NUM(o, r, p_lift);
        NUM(o, r, p_fwd); NUM(o, r, altitude_m); NUM(o, r, airspeed_ms);
        a.push_back(o);
    }
    return a;
}

void t_controls_defaults(const json& g) {
    cmp(g.at("flight"), flight_controls_json(FlightControls{}), "controls_defaults/flight");
    cmp(g.at("fixedwing"), cruise_controls_json(CruiseControls{}), "controls_defaults/fixedwing");
    cmp(g.at("vtol"), vtol_controls_json(VtolControls{}), "controls_defaults/vtol");
}

void run_flight(const json& run) {
    const std::string base = "flight/" + run.at("name").get<std::string>();
    LiveFlight f(run_spec(run), run.at("ctor").at("n_rotors").get<int>(), run.at("ctor").at("history").get<std::size_t>());
    const json& ops = run.at("ops");
    for (std::size_t i = 0; i < ops.size(); ++i) {
        const json& op = ops[i];
        const std::string name = op.at("op").get<std::string>();
        json act;
        if (name == "step") {
            const FlightRecord* r = f.step(D(op.at("dt")));
            act["ret"] = r ? flight_json(*r) : json(nullptr);
        } else if (name == "set") {
            set_flight(f.controls, op.at("kwargs"));
            act["controls"] = flight_controls_json(f.controls);
        } else if (name == "reset") {
            f.reset();
        } else {
            throw std::runtime_error("unknown op " + name);
        }
        json st;
        st["t"] = num(f.t); st["status"] = f.status; st["reason"] = f.reason;
        st["hist_len"] = f.history.size(); st["soc"] = num(f.pack().soc());
        st["mass_kg"] = num(f.total_mass()); st["has_last"] = f.last.has_value();
        act["state"] = st;
        compare_op(op, act, base + "/ops[" + std::to_string(i) + "]");
    }
    cmp(run.at("history"), flight_hist(f.history), base + "/history");
}

void run_cruise(const json& run) {
    const std::string base = "cruise/" + run.at("name").get<std::string>();
    LiveCruise f(run_spec(run), run.at("ctor").at("history").get<std::size_t>());
    const json& ops = run.at("ops");
    for (std::size_t i = 0; i < ops.size(); ++i) {
        const json& op = ops[i];
        const std::string name = op.at("op").get<std::string>();
        json act;
        bool lax = false;
        if (name == "step") {
            const CruiseRecord* r = f.step(D(op.at("dt")));
            act["ret"] = r ? cruise_json(*r) : json(nullptr);
            lax = op.at("ret").is_object() && !op.at("ret").contains("duty");
        } else if (name == "step_raises") {
            // Python raises ZeroDivisionError, the port std::domain_error
            try {
                f.step(D(op.at("dt")));
                act["raises"] = json(nullptr);
            } catch (const std::domain_error&) {
                act["raises"] = "ZeroDivisionError";
            }
        } else if (name == "set") {
            set_cruise(f.controls, op.at("kwargs"));
            act["controls"] = cruise_controls_json(f.controls);
        } else if (name == "reset") {
            f.reset();
        } else if (name == "sweep") {
            act["v_air_before"] = num(f.prop().v_air);
            const Sweep s = f.sweep_power(op.at("n").get<int>());
            json ret;
            ret["v_stall_ms"] = num(s.v_stall_ms);
            json pts = json::array();
            for (const SweepPoint& p : s.points) {
                json o;
                o["v"] = num(p.v); o["p_pack_in"] = opt(p.p_pack_in); o["p_drag"] = num(p.p_drag);
                pts.push_back(o);
            }
            ret["points"] = pts;
            act["ret"] = ret;
            act["v_air_after"] = num(f.prop().v_air);
        } else if (name == "solve_at") {
            const SolveAt s = f.solve_at(D(op.at("v")), D(op.at("rho")), D(op.at("climb_ms")));
            act["aero"] = aero_json(s.aero);
            act["point"] = s.point ? point_json(*s.point) : json(nullptr);
            act["reason"] = s.reason.empty() ? json(nullptr) : json(s.reason);   // Python: None when it can hold
        } else {
            throw std::runtime_error("unknown op " + name);
        }
        json st;
        st["t"] = num(f.t); st["status"] = f.status; st["reason"] = f.reason;
        st["hist_len"] = f.history.size(); st["soc"] = num(f.pack().soc());
        st["mass_kg"] = num(f.total_mass()); st["distance_m"] = num(f.distance_m);
        st["has_last"] = f.last.has_value(); st["v_air"] = num(f.prop().v_air);
        act["state"] = st;
        compare_op(op, act, base + "/ops[" + std::to_string(i) + "]", lax);
    }
    cmp(run.at("history"), cruise_hist(f.history), base + "/history");
}

void run_vtol(const json& run) {
    const std::string base = "vtol/" + run.at("name").get<std::string>();
    LiveVTOL f(run_spec(run), run.at("ctor").at("history").get<std::size_t>());
    const json& ops = run.at("ops");
    for (std::size_t i = 0; i < ops.size(); ++i) {
        const json& op = ops[i];
        const std::string name = op.at("op").get<std::string>();
        json act;
        if (name == "step") {
            const VtolRecord* r = f.step(D(op.at("dt")));
            act["ret"] = r ? vtol_json(*r) : json(nullptr);
        } else if (name == "set") {
            set_vtol(f.controls, op.at("kwargs"));
            act["controls"] = vtol_controls_json(f.controls);
        } else if (name == "reset") {
            f.reset();
        } else if (name == "launch") {
            f.launch();
        } else {
            throw std::runtime_error("unknown op " + name);
        }
        json st;
        st["t"] = num(f.t); st["phase"] = phase_name(f.phase); st["status"] = f.status; st["reason"] = f.reason;
        st["alt"] = num(f.alt); st["v"] = num(f.v); st["x"] = num(f.x);
        st["energy"] = totals_json(f.energy); st["seconds"] = totals_json(f.seconds);
        st["hist_len"] = f.history.size(); st["soc"] = num(f.pack().soc());
        st["mass_kg"] = num(f.mass()); st["has_last"] = f.last.has_value(); st["v_air"] = num(f.prop().v_air);
        act["state"] = st;
        compare_op(op, act, base + "/ops[" + std::to_string(i) + "]");
    }
    cmp(run.at("history"), vtol_hist(f.history), base + "/history");
}

void run_simulator(const json& run) {
    const std::string base = "simulator/" + run.at("name").get<std::string>();
    const json spec = run.at("spec");
    auto v = build_vehicle(spec);
    Powertrain pt(*v->pack, *v->inverter, *v->motor, v->propeller.get());
    Simulator sim(pt, phases_from_json(run.at("phases")), D(run.at("dt")), D(run.at("rho")));
    const json& ops = run.at("ops");
    for (std::size_t i = 0; i < ops.size(); ++i) {
        const json& op = ops[i];
        const std::string name = op.at("op").get<std::string>();
        json act;
        if (name == "step") {
            const StepRecord* r = sim.step();
            act["ret"] = r ? step_json(*r) : json(nullptr);
        } else if (name == "run") {
            const std::optional<double> mt = op.at("max_time").is_null() ? std::nullopt : std::optional<double>(D(op.at("max_time")));
            act["ret"] = summary_json(sim.run(mt));
        } else if (name == "summarise") {
            act["ret"] = summary_json(sim.summarise());
        } else if (name == "stop_reason") {
            const std::string s = sim.stop_reason();
            act["ret"] = s.empty() ? json(nullptr) : json(s);
        } else if (name == "demand") {
            const MissionPhase* p = sim.demand(D(op.at("t")));
            act["ret"] = p ? json::array({p->name, num(p->thrust_n)}) : json::array({nullptr, nullptr});
        } else if (name == "reset") {
            sim.reset();
        } else if (name == "clear_stop") {
            sim.stopped_because.clear();
        } else {
            throw std::runtime_error("unknown op " + name);
        }
        json st;
        st["t"] = num(sim.t);
        st["stopped_because"] = sim.stopped_because.empty() ? json(nullptr) : json(sim.stopped_because);
        st["log_len"] = sim.log.size(); st["soc"] = num(v->pack->soc());
        act["state"] = st;
        json exp = op;
        for (const char* k : {"op", "max_time", "t"}) exp.erase(k);
        // "t" is an input of the demand op but also a key of the state: only the top level one goes
        cmp(exp, act, base + "/ops[" + std::to_string(i) + "]");
    }
    json log = json::array();
    for (const StepRecord& r : sim.log) log.push_back(step_json(r));
    cmp(run.at("log"), log, base + "/log");
}

// ------------------------------------------------------------------ free functions
void t_free(const json& g) {
    for (const auto& c : g.at("air_density")) {
        const json& a = c.at("args");
        cmp(c.at("ok"), num(air_density(D(a[0]), D(a[1]))), "free/air_density");
    }
    cmp(g.at("air_density_defaults"), json::array({num(air_density()), num(air_density(1000.0)), num(air_density(0.0, 30.0))}),
        "free/air_density_defaults");
    for (const auto& c : g.at("station_keeping")) {
        const json& a = c.at("args");
        // 4 args: Python defaults n_rotors=4, g=9.81; 5 args: n given; 6 args: n and g
        const StationKeeping sk = a.size() == 6
            ? station_keeping(D(a[0]), D(a[1]), D(a[2]), D(a[3]), a[4].get<int>(), D(a[5]))
            : a.size() == 5 ? station_keeping(D(a[0]), D(a[1]), D(a[2]), D(a[3]), a[4].get<int>())
                            : station_keeping(D(a[0]), D(a[1]), D(a[2]), D(a[3]));
        cmp(c.at("ok"), sk_json(sk), "free/station_keeping");
    }
    for (const auto& c : g.at("gust")) {
        const json& a = c.at("args");
        cmp(c.at("ok"), num(gust(D(a[0]), D(a[1]), D(a[2]))), "free/gust");
    }
    for (const auto& c : g.at("cruise")) {
        const json& a = c.at("args");
        const Airframe af = airframe_from_json(a[3]);
        const Aero r = a.size() == 5 ? cruise(D(a[0]), D(a[1]), D(a[2]), af, D(a[4]))
                                     : cruise(D(a[0]), D(a[1]), D(a[2]), af);
        cmp(c.at("ok"), aero_json(r), "free/cruise");
    }
    // Python raises ZeroDivisionError at airspeed 0; the port throws std::domain_error
    ++g_compared;
    try {
        cruise(1.0, 0.0, 1.225, airframe_from_json(mission_spec("fixedwing_demo.json").at("airframe")));
        fail("free/cruise/v0", "did not throw");
    } catch (const std::domain_error&) {}
}

// ------------------------------------------------------------------ vehicle summaries
json airframe_json(const Airframe& a, bool with_lift_system) {
    json o;
    NUM(o, a, span_m); NUM(o, a, wing_area_m2); NUM(o, a, cd0);
    if (with_lift_system) NUM(o, a, cd0_lift_system);
    NUM(o, a, oswald_e); NUM(o, a, cl_max); NUM(o, a, alpha_l0_deg); NUM(o, a, dry_mass_kg);
    return o;
}

void t_vehicle(const json& g) {
    const json demo = mission_spec("mission_demo.json");
    {
        LiveFlight f(demo, 6);
        const VehicleSummary s = f.vehicle_summary();
        json o;
        o["rotors"] = s.rotors; o["pack"] = s.pack; NUM(o, s, pack_mass_kg); o["propeller"] = s.propeller;
        o["motor"] = s.motor; NUM(o, s, tip_speed_max); NUM(o, s, energy_wh);
        cmp(g.at("multirotor_6"), o, "vehicle/multirotor_6");
    }
    {
        LiveCruise f(mission_spec("fixedwing_demo.json"));
        const VehicleSummary s = f.vehicle_summary();
        json o;
        o["title"] = s.title; o["pack"] = s.pack; NUM(o, s, pack_mass_kg); o["propeller"] = s.propeller;
        o["motor"] = s.motor; o["airframe"] = airframe_json(*s.airframe, false); NUM(o, s, j_max);
        NUM(o, s, tip_speed_max); NUM(o, s, energy_wh);
        cmp(g.at("fixed_wing"), o, "vehicle/fixed_wing");
    }
    {
        LiveVTOL f(mission_spec("vtol_demo.json"));
        const VehicleSummary s = f.vehicle_summary();
        json o;
        o["title"] = s.title; o["pack"] = s.pack; o["lift_prop"] = s.propeller; o["cruise_prop"] = s.cruise_propeller;
        o["airframe"] = airframe_json(*s.airframe, true); NUM(o, s, pack_mass_kg);
        cmp(g.at("vtol"), o, "vehicle/vtol");
    }
    cmp(g.at("pack_text_int_capacity"), pack_description(g.at("spec_int_capacity")), "vehicle/pack_text_int_capacity");
}

// ------------------------------------------------------------------ the demo mission function
void t_run_mission(const json& g) {
    const json& demo = g.at("simulator")[0];
    if (demo.at("name").get<std::string>() != "demo_mission") throw std::runtime_error("golden run 0 is not demo_mission");
    const MissionRun r = run_mission_file(std::string(AETHER_MISSIONS_DIR) + "/mission_demo.json");
    json log = json::array();
    for (const StepRecord& s : r.log) log.push_back(step_json(s));
    cmp(demo.at("log"), log, "run_mission/log");
    for (const auto& op : demo.at("ops"))
        if (op.at("op") == "run") cmp(op.at("ret"), summary_json(r.summary), "run_mission/summary");
    ++g_compared;
    if (r.name != "Inspection Mission 1") fail("run_mission/name", r.name);
    ++g_compared;
    if (r.dt != 1.0) fail("run_mission/dt", "dt differs");
}

// ------------------------------------------------------------------ timing
void bench() {
    using clock = std::chrono::steady_clock;
    const int N = 3000;
    const double dt = 0.02;     // the UI timer
    auto run = [&](const char* name, auto&& make, auto&& step_once) {
        auto obj = make();
        double total_s = 0.0;
        int done = 0;
        for (int i = 0; i < N; ++i) {
            const auto t0 = clock::now();
            step_once(*obj, dt);
            total_s += std::chrono::duration<double>(clock::now() - t0).count();
            ++done;
        }
        std::printf("bench %-12s %d steps of dt %.2f s: mean %.1f us per step()\n", name, done, dt, 1e6 * total_s / done);
    };
    auto big_pack = [](json spec) { spec["cell"]["capacity_ah"] = 1000.0; return spec; };   // never empties
    const json demo = big_pack(mission_spec("mission_demo.json"));
    const json plane = big_pack(mission_spec("fixedwing_demo.json"));
    const json quad = big_pack(mission_spec("vtol_demo.json"));
    run("LiveFlight", [&] { return std::make_unique<LiveFlight>(demo); }, [](LiveFlight& f, double d) { f.step(d); });
    run("LiveCruise", [&] { return std::make_unique<LiveCruise>(plane); }, [](LiveCruise& f, double d) { f.step(d); });
    run("LiveVTOL", [&] { auto f = std::make_unique<LiveVTOL>(quad); f->launch(); return f; },
        [](LiveVTOL& f, double d) { if (f.phase == FlightPhase::Landed) f.launch(); f.step(d); });
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--bench") {
        try { bench(); } catch (const std::exception& e) { std::printf("bench aborted by exception: %s\n", e.what()); return 1; }
        return 0;
    }
    const std::string golden_path = argc > 1 ? argv[1] : AETHER_GOLDEN_JSON;
    json g;
    try {
        g = read_json(golden_path);
    } catch (const std::exception& e) {
        std::printf("cannot read %s: %s\n", golden_path.c_str(), e.what());
        return 1;
    }
    std::printf("golden file %s\nmissions    %s\n", golden_path.c_str(), AETHER_MISSIONS_DIR);

    auto section = [&](const char* name, auto&& fn) {
        const long before = g_compared;
        try {
            fn();
        } catch (const std::exception& e) {
            ++g_failed;
            std::printf("FAIL %s: aborted by exception: %s\n", name, e.what());
        }
        g_per_class[name] = g_compared - before;
    };
    section("controls_defaults", [&] { t_controls_defaults(g.at("controls_defaults")); });
    section("free_functions", [&] { t_free(g.at("free")); });
    section("vehicle_summary", [&] { t_vehicle(g.at("vehicle")); });
    section("Simulator", [&] { for (const auto& r : g.at("simulator")) run_simulator(r); });
    section("run_mission", [&] { t_run_mission(g); });
    section("LiveFlight", [&] { for (const auto& r : g.at("flight")) run_flight(r); });
    section("LiveCruise", [&] { for (const auto& r : g.at("cruise")) run_cruise(r); });
    section("LiveVTOL", [&] { for (const auto& r : g.at("vtol")) run_vtol(r); });

    for (const auto& kv : g_per_class) std::printf("  %-18s %ld values\n", kv.first.c_str(), kv.second);
    std::printf("compared %ld values, %ld failed\n", g_compared, g_failed);
    std::printf("largest relative difference %.3g at %s\n", g_max_rel, g_max_rel_path.c_str());
    std::printf(g_failed == 0 ? "PASS sim_golden\n" : "FAIL sim_golden\n");
    return g_failed == 0 ? 0 : 1;
}

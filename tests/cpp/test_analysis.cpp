// Golden test: the C++ analysis layer must reproduce what the Python analysis layer wrote to
// tests/golden/analysis.json (made by tests/golden/dump_analysis.py).
//
// Every number is compared with  |a - b| <= 1e-9 + 1e-6 * max(|a|, |b|).  Booleans and strings
// (the validation report text included) must match exactly, and so must the NAME of an expected
// exception. Plain main(), no framework, exit code 1 on any failure.
//
// Python exception -> C++ exception:  ValueError -> std::invalid_argument, FileExistsError ->
// FileExistsError, NotConverged / ThrustUnreachable -> the same names.
//
// What the golden file cannot say is tested directly at the end (t_behaviour): freeze() refusing to
// overwrite, the fingerprint changing with every parameter, compare() refusing a changed model.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/bench_demos.hpp"
#include "aether/emulator.hpp"
#include "aether/figures.hpp"
#include "aether/inverter_analyser.hpp"
#include "aether/motor_analyser.hpp"
#include "aether/powertrain.hpp"
#include "aether/pyformat.hpp"
#include "aether/validate.hpp"
#include "aether/wire.hpp"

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
long g_section_start = 0;
double g_max_rel = 0.0;          // largest |a - b| / max(|a|, |b|) seen where max(|a|, |b|) > 1e-9
std::string g_max_rel_path;
std::string g_section;

void fail(const std::string& path, const std::string& msg) {
    ++g_failed;
    if (g_failed <= 40) std::printf("FAIL %s: %s\n", path.c_str(), msg.c_str());
}

// one boolean check, counted as one compared value
void check(bool ok, const std::string& path, const std::string& msg) {
    ++g_compared;
    if (!ok) fail(path, msg);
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
double D(const json& j, const char* key) { return D(j.at(key)); }

bool close(double a, double b) {
    if (std::isnan(a) || std::isnan(b)) return std::isnan(a) && std::isnan(b);
    if (std::isinf(a) || std::isinf(b)) return a == b;
    return std::fabs(a - b) <= 1e-9 + 1e-6 * std::fmax(std::fabs(a), std::fabs(b));
}

// recursive compare of the expected (golden) tree against what the C++ produced
void cmp(const json& exp, const json& act, const std::string& path) {
    if (exp.is_object()) {
        if (!act.is_object()) { ++g_compared; fail(path, "expected an object"); return; }
        for (auto it = exp.begin(); it != exp.end(); ++it) {
            if (!act.contains(it.key())) { ++g_compared; fail(path + "/" + it.key(), "missing in C++ result"); continue; }
            cmp(it.value(), act.at(it.key()), path + "/" + it.key());
        }
        for (auto it = act.begin(); it != act.end(); ++it)
            if (!exp.contains(it.key())) { ++g_compared; fail(path + "/" + it.key(), "extra key in C++ result"); }
        return;
    }
    if (exp.is_array()) {
        if (!act.is_array() || act.size() != exp.size()) { ++g_compared; fail(path, "array size differs"); return; }
        for (std::size_t i = 0; i < exp.size(); ++i) cmp(exp[i], act[i], path + "[" + std::to_string(i) + "]");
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
        if (!act.is_string() || act.get<std::string>() != exp.get<std::string>())
            fail(path, "string differs:\n--- expected\n" + exp.get<std::string>() + "\n--- got\n" + (act.is_string() ? act.get<std::string>() : act.dump()));
        return;
    }
    fail(path, "unhandled json type");
}

void begin(const char* name) { g_section = name; g_section_start = g_compared; }
void end() { std::printf("  %-22s %8ld values\n", g_section.c_str(), g_compared - g_section_start); }

// ---------------------------------------------------------------- exceptions
std::string run_name(const std::function<void()>& f, std::string* msg = nullptr) {
    try {
        f();
        return "";
    } catch (const FileExistsError& e) { if (msg) *msg = e.what(); return "FileExistsError";
    } catch (const NotConverged& e) { if (msg) *msg = e.what(); return "NotConverged";
    } catch (const ThrustUnreachable& e) { if (msg) *msg = e.what(); return "ThrustUnreachable";
    } catch (const std::invalid_argument& e) { if (msg) *msg = e.what(); return "ValueError";
    } catch (const std::exception& e) { if (msg) *msg = e.what(); return std::string("other: ") + e.what();
    }
}

// golden record: {"ok": x} or {"raises": name}
void check_record(const json& rec, const std::string& path, const std::function<json()>& f) {
    json out;
    const std::string name = run_name([&] { out = f(); });
    if (rec.contains("raises")) check(name == rec.at("raises").get<std::string>(), path, "expected raise " + rec.at("raises").get<std::string>() + ", got '" + name + "'");
    else if (!name.empty()) check(false, path, "unexpected exception " + name);
    else cmp(rec.at("ok"), out, path);
}

// ---------------------------------------------------------------- C++ results as json
json jv(const std::vector<double>& v) { return json(v); }

json motor_point_json(const MotorSweepPoint& p) {
    if (!p.ok) return {{"rpm", p.rpm}, {"u_terminal", p.u_terminal}, {"error", p.error}};
    return {{"rpm", p.rpm}, {"u_terminal", p.u_terminal}, {"omega", p.omega}, {"e_back", p.e_back}, {"v_drop", p.v_drop},
            {"torque", p.torque}, {"P_in", p.P_in}, {"P_out", p.P_out}, {"P_copper", p.P_copper}, {"P_noload", p.P_noload},
            {"eta", p.eta}, {"I", p.I}, {"over_current", p.over_current}};
}
json inverter_point_json(const InverterSweepPoint& p) {
    return {{"u_dc", p.u_dc}, {"duty", p.duty}, {"u_ac", p.u_ac}, {"i_ac", p.i_ac}, {"i_dc", p.i_dc}, {"p_ac", p.p_ac},
            {"p_dc", p.p_dc}, {"p_conduction", p.p_conduction}, {"p_switching", p.p_switching}, {"p_loss", p.p_loss},
            {"eta", p.eta}, {"over_current", p.over_current}, {"over_voltage", p.over_voltage}};
}
json opt(const std::optional<double>& v) { return v ? json(*v) : json(nullptr); }
json row_json(const ValidationRow& r) {
    return {{"point", r.point}, {"config", r.config}, {"req", r.req}, {"signal", r.signal}, {"predicted", opt(r.predicted)},
            {"measured", opt(r.measured)}, {"error", opt(r.error)}, {"error_rel", opt(r.error_rel)}, {"tolerance", opt(r.tolerance)},
            {"verdict", r.verdict}};
}
json rows_json(const std::vector<ValidationRow>& rows) {
    json j = json::array();
    for (const auto& r : rows) j.push_back(row_json(r));
    return j;
}
json summary_json(const Summary& s) {
    json by = json::object();
    for (const auto& b : s.by_signal)
        by[b.signal] = {{"n", b.n}, {"mean_error", b.mean_error}, {"spread", b.spread}, {"worst_error", b.worst_error},
                        {"worst_point", b.worst_point}, {"systematic", b.systematic}, {"n_fail", b.n_fail}};
    return {{"n_rows", s.n_rows}, {"n_pass", s.n_pass}, {"n_fail", s.n_fail}, {"n_missing", s.n_missing},
            {"by_signal", by}, {"verdict", s.verdict}};
}
json spec_json(const Spec& s) {
    json reqs = json::array(), pts = json::array();
    for (const auto& r : s.requirements)
        reqs.push_back({{"id", r.id}, {"signal", r.signal}, {"unit", r.unit}, {"tolerance", {{"type", r.tolerance.type}, {"value", r.tolerance.value}}},
                        {"applies_to", r.applies_to}, {"justification", r.justification}, {"falsifies", r.falsifies},
                        {"independent", r.independent}});
    for (const auto& p : s.points) pts.push_back({{"id", p.id}, {"duty", p.duty}});
    return {{"id", s.id}, {"title", s.title}, {"configurations", s.configurations}, {"points", pts}, {"requirements", reqs}};
}
json point_json(const Point& p) {
    return {{"duty", p.duty}, {"rpm", p.rpm}, {"thrust", p.thrust}, {"torque", p.torque}, {"i_dc", p.i_dc}, {"u_dc", p.u_dc},
            {"p_pack_in", p.p_pack_in}, {"p_mech", p.p_mech}, {"eta_total", p.eta_total}};
}
json row_shadow_json(const ShadowRow& r) {
    return {{"t", r.t}, {"throttle", r.throttle}, {"real_u_bus", r.real_u_bus}, {"sim_u_bus", r.sim_u_bus},
            {"real_i_dc", r.real_i_dc}, {"sim_i_dc", r.sim_i_dc}, {"real_rpm", r.real_rpm}, {"sim_rpm", r.sim_rpm}};
}

// ---------------------------------------------------------------- builders from golden records
Motor make_motor(const json& m) {
    return Motor(m.at("name").get<std::string>(), D(m, "k_e"), D(m, "R_phase"), D(m, "i_no_load"), m.at("pole_pairs").get<int>(),
                 D(m, "i_max"), D(m, "v_max"), m.contains("r_thermal") ? D(m, "r_thermal") : 0.5);
}
Inverter make_inverter(const json& i) {
    return Inverter(i.at("name").get<std::string>(), D(i, "i_max"), D(i, "u_max"), D(i, "r_ds_on"), i.at("n_conducting").get<int>(),
                    D(i, "f_sw"), D(i, "e_sw"), D(i, "u_sw_ref"), D(i, "i_sw_ref"));
}
std::vector<double> dvec(const json& j) {
    std::vector<double> v;
    for (const auto& x : j) v.push_back(D(x));
    return v;
}
// Record: the id and every entry that is a number (or a "nan" / "inf" string)
Record record_from(const json& j) {
    Record r;
    r.id = j.at("id").get<std::string>();
    for (auto it = j.begin(); it != j.end(); ++it) {
        double v = 0.0;
        if (it.key() != "id" && as_double(it.value(), v)) r.values[it.key()] = v;
    }
    return r;
}
std::vector<Record> records_from(const json& j) {
    std::vector<Record> out;
    for (const auto& r : j) out.push_back(record_from(r));
    return out;
}
Frozen frozen_from(const json& j) {
    Frozen f;
    f.spec_id = j.at("spec_id").get<std::string>();
    f.frozen_at = j.at("frozen_at").get<std::string>();
    f.model_fingerprint = j.at("model_fingerprint").get<std::string>();
    f.predictions = records_from(j.at("predictions"));
    return f;
}
Spec spec_from_text(const std::string& text) { return spec_from_json(Json::parse(text)); }

VirtualBenchParams bench_params(const json& p) {
    VirtualBenchParams v;
    v.noise_i_dc_std = v.noise_rpm_std = v.noise_v_std = v.noise_temp_std = 0.0;      // noise off, see test_hardware.cpp
    if (p.contains("k_e")) v.k_e = D(p, "k_e");
    if (p.contains("r_phase_20c")) v.r_phase_20c = D(p, "r_phase_20c");
    if (p.contains("r_internal_pack")) v.r_internal_pack = D(p, "r_internal_pack");
    if (p.contains("c_q")) v.c_q = D(p, "c_q");
    if (p.contains("adc_bits")) v.adc_bits = p.at("adc_bits").get<int>();
    if (p.contains("v_full_scale")) v.v_full_scale = D(p, "v_full_scale");
    if (p.contains("i_full_scale")) v.i_full_scale = D(p, "i_full_scale");
    if (p.contains("temp_ambient")) v.temp_ambient = D(p, "temp_ambient");
    return v;
}

// What the app's socket client will be: command bytes out, response bytes back. Here the server's
// side is serve_request() on a VirtualBench, so the whole wire path of the Python demo (client frame,
// server logic, telemetry frame, client parse) is exercised without a socket.
struct LoopbackBench : BenchInterface {
    VirtualBench inner;
    WireMode mode;
    std::string pending;
    LoopbackBench(const VirtualBenchParams& p, WireMode m) : inner(p), mode(m) {}
    void connect() override { inner.connect(); }
    void disconnect() override { inner.disconnect(); }
    void command_duty(double duty, double u_bus = 24.0) override {
        pending = serve_request(inner, client_command_frame(mode, duty, u_bus), mode);
    }
    Telemetry read_telemetry() override { return parse_telemetry_frame(mode, pending); }
};

// ================================================================ sections
void t_builders(const json& g) {
    begin("builders");
    int k = 0;
    for (const auto& c : g.at("readme")) {
        const std::string path = "readme[" + std::to_string(k++) + "]";
        const auto rig = build_powertrain(D(c, "soc"), D(c, "c_q"));
        const double duties[5] = {0.0, 0.1, 0.35, 0.6, 1.0};
        for (int i = 0; i < 5; ++i)
            check_record(c.at("points")[i], path + "/points[" + std::to_string(i) + "]", [&]() -> json { return point_json(rig->powertrain.solve_loaded(duties[i])); });
        cmp(c.at("pack"), {{"u_ocv", rig->pack.u_ocv()}, {"r_internal", rig->pack.r_internal()}, {"mass_kg", rig->pack.mass_kg()}}, path + "/pack");
    }
    const auto rig = make_nominal_powertrain();
    const double duties[5] = {0.0, 0.2, 0.5, 0.9, 1.0};
    const json& n = g.at("nominal");
    for (int i = 0; i < 5; ++i)
        check_record(n.at("points")[i], "nominal/points[" + std::to_string(i) + "]", [&]() -> json { return point_json(rig->powertrain.solve_loaded(duties[i])); });
    cmp(n.at("pack"), {{"u_ocv", rig->pack.u_ocv()}, {"r_internal", rig->pack.r_internal()}, {"mass_kg", rig->pack.mass_kg()}}, "nominal/pack");
    end();
}

void t_figures(const json& g) {
    begin("figures");
    {
        const OperatingPointFigure f = operating_point_figure();
        json lines = json::array();
        for (const auto& l : f.motor_lines)
            lines.push_back({{"duty", l.duty}, {"shade", l.shade}, {"rpm", jv(l.rpm)}, {"torque", jv(l.torque)}, {"settle_rpm", l.settle_rpm},
                             {"settle_torque_nm", l.settle_torque_nm}, {"settle_thrust_n", l.settle_thrust_n}, {"annotation", l.annotation}});
        cmp(g.at("operating_point"), {{"rpm", jv(f.rpm)}, {"prop_torque", jv(f.prop_torque)}, {"motor_lines", lines}}, "operating_point");
    }
    {
        const ChainSweepFigure f = chain_sweep_figure();
        cmp(g.at("chain_sweep"), {{"duty", jv(f.duty)}, {"rpm", jv(f.rpm)}, {"thrust_n", jv(f.thrust_n)}, {"i_dc_a", jv(f.i_dc_a)},
                                  {"u_dc_v", jv(f.u_dc_v)}, {"eta_total_pct", jv(f.eta_total_pct)}, {"peak_index", f.peak_index},
                                  {"peak_eta_pct", f.peak_eta_pct}, {"peak_duty", f.peak_duty}, {"peak_label", f.peak_label}}, "chain_sweep");
    }
    {
        const ValidationFigure f = validation_figure();
        cmp(g.at("validation"), {{"duty", jv(f.duty)}, {"i_pred_a", jv(f.i_pred_a)}, {"i_meas_a", jv(f.i_meas_a)}, {"band_lo_a", jv(f.band_lo_a)},
                                 {"band_hi_a", jv(f.band_hi_a)}, {"error_pct", jv(f.error_pct)}, {"outside_band", f.outside_band},
                                 {"point_labels", f.point_labels}, {"mean_error_pct", f.mean_error_pct}, {"mean_label", f.mean_label}}, "validation");
    }
    end();
}

json curve_json(const DischargeCurve& c) {
    return {{"capacity_ah", c.capacity_ah}, {"t_min", jv(c.t_min)}, {"soc_pct", jv(c.soc_pct)}, {"u_term_v", jv(c.u_term_v)},
            {"runtime_min", c.runtime_min}, {"annotation", c.annotation}};
}

void t_capacity(const json& g) {
    begin("capacity_demo");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const CapacityDemo d = capacity_demo(D(c, "current_a"), D(c, "dt_s"));
        cmp(c, {{"current_a", d.current_a}, {"dt_s", d.dt_s}, {"checks_pass", d.checks_pass}, {"runtime_ratio", d.runtime_ratio},
                {"curves", json::array({curve_json(d.small_cell), curve_json(d.big_cell)})}}, "capacity[" + std::to_string(k++) + "]");
    }
    k = 0;
    for (const auto& b : g.at("bad"))
        check(run_name([&] { capacity_demo(D(b, "current_a"), D(b, "dt_s")); }) == "ValueError", "capacity/bad[" + std::to_string(k++) + "]", "no ValueError");
    end();
}

void t_load_types(const json& g) {
    begin("load_types_demo");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const LoadTypesDemo d = load_types_demo(D(c, "i_start_a"), D(c, "dt_s"));
        json runs = json::array();
        for (const auto& r : d.runs)
            runs.push_back({{"label", r.label}, {"mode", r.mode}, {"setpoint", r.setpoint}, {"t_min", jv(r.t_min)}, {"i_a", jv(r.i_a)},
                            {"u_v", jv(r.u_v)}, {"runtime_min", r.runtime_min}, {"legend", r.legend}});
        cmp(c, {{"i_start_a", d.i_start_a}, {"dt_s", d.dt_s}, {"r_load_ohm", d.r_load_ohm}, {"p_load_w", d.p_load_w}, {"runs", runs},
                {"checks_pass", d.checks_pass}}, "load_types[" + std::to_string(k++) + "]");
    }
    k = 0;
    for (const auto& b : g.at("bad"))
        check(run_name([&] { load_types_demo(D(b, "i_start_a"), D(b, "dt_s")); }) == "ValueError", "load_types/bad[" + std::to_string(k++) + "]", "no ValueError");
    end();
}

MotorSweepPoint motor_point_from(const json& j) {
    MotorSweepPoint p{};
    p.rpm = D(j, "rpm");
    p.u_terminal = D(j, "u_terminal");
    if (j.contains("error")) {
        p.ok = false;
        p.error = j.at("error").get<std::string>();
        return p;
    }
    p.omega = D(j, "omega"); p.e_back = D(j, "e_back"); p.v_drop = D(j, "v_drop"); p.torque = D(j, "torque");
    p.P_in = D(j, "P_in"); p.P_out = D(j, "P_out"); p.P_copper = D(j, "P_copper"); p.P_noload = D(j, "P_noload");
    p.eta = D(j, "eta"); p.I = D(j, "I"); p.over_current = j.at("over_current").get<bool>();
    return p;
}

json balance_json(const std::vector<PowerBalanceEntry>& v) {
    json j = json::array();
    for (const auto& e : v) j.push_back({{"rpm", e.rpm}, {"u_terminal", e.u_terminal}, {"power_balance_error", e.power_balance_error}});
    return j;
}
json peak_json(const std::optional<MotorSweepPoint>& p) { return p ? motor_point_json(*p) : json(nullptr); }

void t_motor_analyser(const json& g) {
    begin("motor_analyser");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "motor[" + std::to_string(k++) + "]";
        const Motor m = make_motor(c.at("motor"));
        const Motor_analyser an(m);
        const auto pts = an.sweep(dvec(c.at("rpm_range")), dvec(c.at("u_range")));
        json pj = json::array();
        for (const auto& p : pts) pj.push_back(motor_point_json(p));
        cmp(c.at("points"), pj, path + "/points");
        cmp(c.at("power_balance"), balance_json(an.power_balance_error(pts)), path + "/power_balance");
        cmp(c.at("peak"), peak_json(an.peak_efficiency(pts)), path + "/peak");
    }
    k = 0;
    const Motor m = make_motor(g.at("cases")[0].at("motor"));
    const Motor_analyser an(m);
    for (const auto& c : g.at("manual")) {
        const std::string path = "motor/manual[" + std::to_string(k++) + "]";
        std::vector<MotorSweepPoint> pts;
        for (const auto& p : c.at("points")) pts.push_back(motor_point_from(p));
        cmp(c.at("power_balance"), balance_json(an.power_balance_error(pts)), path + "/power_balance");
        cmp(c.at("peak"), peak_json(an.peak_efficiency(pts)), path + "/peak");
    }
    end();
}

InverterSweepPoint inverter_point_from(const json& j) {
    InverterSweepPoint p{};
    p.u_dc = D(j, "u_dc"); p.duty = D(j, "duty"); p.u_ac = D(j, "u_ac"); p.i_ac = D(j, "i_ac"); p.i_dc = D(j, "i_dc");
    p.p_ac = D(j, "p_ac"); p.p_dc = D(j, "p_dc"); p.p_conduction = D(j, "p_conduction"); p.p_switching = D(j, "p_switching");
    p.p_loss = D(j, "p_loss"); p.eta = D(j, "eta"); p.over_current = j.at("over_current").get<bool>(); p.over_voltage = j.at("over_voltage").get<bool>();
    return p;
}

void t_inverter_analyser(const json& g) {
    begin("inverter_analyser");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "inverter[" + std::to_string(k++) + "]";
        const Inverter inv = make_inverter(c.at("inverter"));
        const InverterAnalyser an(inv);
        const auto pts = an.sweep(dvec(c.at("u_dc")), dvec(c.at("duty")), dvec(c.at("i_ac")));
        json pj = json::array();
        for (const auto& p : pts) pj.push_back(inverter_point_json(p));
        cmp(c.at("points"), pj, path + "/points");
        cmp(c.at("power_balance"), json(an.power_balance_error(pts)), path + "/power_balance");
        const auto peak = an.peak_efficiency(pts);
        cmp(c.at("peak"), peak ? inverter_point_json(*peak) : json(nullptr), path + "/peak");
        const LossSplit ls = an.loss_split(pts);
        cmp(c.at("loss_split"), {{"p_conduction", ls.p_conduction}, {"p_switching", ls.p_switching}, {"conduction_share", ls.conduction_share}}, path + "/loss_split");
        json lim = json::array();
        for (const auto& p : an.within_limits(pts)) lim.push_back(inverter_point_json(p));
        cmp(c.at("within_limits"), lim, path + "/within_limits");
        // the same filter and peak on points rebuilt from the golden dicts (the C++ ones are checked above)
        std::vector<InverterSweepPoint> from_golden;
        for (const auto& p : c.at("points")) from_golden.push_back(inverter_point_from(p));
        cmp(c.at("power_balance"), json(an.power_balance_error(from_golden)), path + "/power_balance (golden points)");
    }
    const Inverter inv = make_inverter(g.at("cases")[0].at("inverter"));
    const InverterAnalyser an(inv);
    k = 0;
    for (const auto& b : g.at("bad"))
        check_record(b, "inverter/bad[" + std::to_string(k++) + "]", [&]() -> json { return json(an.sweep(dvec(b.at("u_dc")), dvec(b.at("duty")), dvec(b.at("i_ac"))).size()); });
    json one = json::array();
    for (const auto& p : an.sweep({48.0}, {0.5}, {20.0})) one.push_back(inverter_point_json(p));
    cmp(g.at("scalar").at("points"), one, "inverter/scalar");
    end();
}

// ---------------------------------------------------------------- validate
void t_validate(const json& g, const std::filesystem::path& tmp) {
    begin("validate");
    const std::string missions = AETHER_MISSIONS_DIR;
    {
        const json& f = g.at("spec_file");
        cmp(f.at("spec"), spec_json(load_spec(missions + "/" + f.at("file").get<std::string>())), "spec_file");
    }
    int k = 0;
    for (const auto& s : g.at("spec_inline")) cmp(s.at("struct"), spec_json(spec_from_text(s.at("spec_text").get<std::string>())), "spec_inline[" + std::to_string(k++) + "]");
    for (const auto& f : g.at("not_specs")) {
        const std::string name = f.at("file").get<std::string>();
        std::string msg;
        const std::string r = run_name([&] { load_spec(missions + "/" + name); }, &msg);
        // Python reads any JSON; the typed Spec needs _meta.id and requirements
        if (f.at("has_requirements").get<bool>()) check(r.empty(), "not_specs/" + name, "load_spec threw " + r + ": " + msg);
        else check(r.rfind("other: bad spec", 0) == 0, "not_specs/" + name, "expected a 'bad spec' error, got '" + r + "'");
    }
    check(run_name([&] { load_spec(missions + "/no_such_file.json"); }).rfind("other: cannot open", 0) == 0, "load_spec/missing file", "no error for a missing file");

    k = 0;
    for (const auto& c : g.at("requirements_for")) {
        const Spec s = spec_from_text(c.at("spec_text").get<std::string>());
        json ids = json::array();
        for (const auto& r : requirements_for(s, c.at("config").get<std::string>())) ids.push_back(r.id);
        cmp(c.at("ids"), ids, "requirements_for[" + std::to_string(k++) + "]");
    }
    k = 0;
    for (const auto& c : g.at("tolerance_of")) {
        const Spec s = spec_from_text(c.at("spec_text").get<std::string>());
        for (const auto& r : s.requirements)
            if (r.id == c.at("req").get<std::string>()) cmp(c.at("out"), json(tolerance_of(r, D(c, "predicted"))), "tolerance_of[" + std::to_string(k) + "]");
        ++k;
    }

    // the canonical text is Python's blob; the hash is checked against an independent FNV-1a reference
    k = 0;
    for (const auto& c : g.at("fingerprint")) {
        const std::string path = "fingerprint[" + std::to_string(k++) + "]";
        const Json params = Json::parse(c.at("parameters").dump());
        cmp(c.at("text"), json(canonical_text(Json::parse(c.at("parameters").dump()))), path + "/text");
        char buf[17];
        std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(fnv1a64(c.at("text").get<std::string>())));
        cmp(c.at("fnv"), json(std::string(buf)), path + "/fnv");
        check(fingerprint(params) == std::string(buf), path + "/fingerprint", "fingerprint is not FNV-1a of the canonical text");
    }
    k = 0;
    for (const auto& c : g.at("fnv_vectors")) {
        char buf[17];
        std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(fnv1a64(c.at("text").get<std::string>())));
        cmp(c.at("fnv"), json(std::string(buf)), "fnv_vectors[" + std::to_string(k++) + "]");
    }

    // a file frozen by Python is read by load_frozen
    {
        const json& f = g.at("python_frozen");
        const auto path = tmp / "from_python.json";
        std::ofstream(path, std::ios::binary) << f.at("text").get<std::string>();
        const Frozen fr = load_frozen(path.string());
        const json& p = f.at("payload");
        cmp(p.at("spec_id"), json(fr.spec_id), "python_frozen/spec_id");
        cmp(p.at("frozen_at"), json(fr.frozen_at), "python_frozen/frozen_at");
        cmp(p.at("model_fingerprint"), json(fr.model_fingerprint), "python_frozen/model_fingerprint");
        cmp(p.at("parameters"), json::parse(fr.parameters.dump()), "python_frozen/parameters");
        json preds = json::array();
        for (const auto& r : fr.predictions) {
            json o = {{"id", r.id}};
            for (const auto& kv : r.values) o[kv.first] = kv.second;
            preds.push_back(o);
        }
        // Python's note (text) and none (null) entries are not numbers and are dropped by the loader
        json expect = json::array({{{"id", "Q1"}, {"rpm", 4000.5}, {"p_dc", 120.25}}, {{"id", "Q2"}, {"rpm", 9000.0}}});
        cmp(expect, preds, "python_frozen/predictions");
    }
    // freeze() with the same inputs writes the same JSON as Python's, the fingerprint aside
    {
        const json& f = g.at("python_freeze_clean");
        const Spec spec = spec_from_text(f.at("spec_text").get<std::string>());
        const Json params = Json::parse(f.at("parameters").dump());
        const auto path = tmp / "cpp_freeze.json";
        const Frozen fr = freeze(records_from(f.at("predictions")), spec, params, path.string(), false, f.at("frozen_at").get<std::string>());
        std::ifstream in(path, std::ios::binary);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        json got = json::parse(text), want = f.at("payload");
        check(fr.model_fingerprint == got.at("model_fingerprint").get<std::string>() && fr.model_fingerprint == fingerprint(params), "freeze/fingerprint", "returned and written fingerprint differ");
        got.erase("model_fingerprint");
        want.erase("model_fingerprint");
        cmp(want, got, "freeze/payload");
        // same layout as Python's json.dumps(indent=2): the lines up to the fingerprint are identical
        // (the keys of "parameters" and of a prediction come out sorted here, in insertion order there)
        const std::string py = f.at("text").get<std::string>();
        const std::string head = py.substr(0, py.find("\"model_fingerprint\""));
        cmp(json(head), json(text.substr(0, head.size())), "freeze/text head");
    }

    k = 0;
    for (const auto& c : g.at("compare")) {
        const std::string path = "compare[" + std::to_string(k++) + " " + c.at("name").get<std::string>() + "]";
        const Spec spec = spec_from_text(c.at("spec_text").get<std::string>());
        const std::string config = c.at("config").get<std::string>();
        const auto rows = compare(frozen_from(c.at("frozen")), records_from(c.at("measured")), spec, config);
        cmp(c.at("rows"), rows_json(rows), path + "/rows");
        const Summary s = summary(rows);
        if (c.contains("summary")) {
            cmp(c.at("summary"), summary_json(s), path + "/summary");
            cmp(c.at("report"), json(format_report(rows, s, spec, config)), path + "/report");
        } else {
            // Python crashes in summary() on a nan error (AttributeError); the port returns a summary
            check(s.n_rows == static_cast<int>(rows.size()) && !format_report(rows, s, spec, config).empty(), path + "/summary", "summary of nan errors");
        }
    }
    {
        const json* base = nullptr;
        for (const auto& c : g.at("compare"))
            if (c.at("name") == "biased 8 %") base = &c;
        const auto rows = compare(frozen_from(base->at("frozen")), records_from(base->at("measured")), spec_from_text(base->at("spec_text").get<std::string>()), "A");
        k = 0;
        for (const auto& b : g.at("bias_ratio")) cmp(b.at("summary"), summary_json(summary(rows, D(b, "ratio"))), "bias_ratio[" + std::to_string(k++) + "]");
    }
    end();
}

// ---------------------------------------------------------------- bench demos
void t_bench_demos(const json& g_sil, const json& g_shadow) {
    begin("bench_sil_demo");
    const Spec spec = load_spec(std::string(AETHER_MISSIONS_DIR) + "/spec_1.json");
    int k = 0;
    for (const auto& c : g_sil) {
        const std::string path = "bench_sil[" + std::to_string(k++) + " " + c.at("path").get<std::string>() + " config " + c.at("config").get<std::string>() + "]";
        const VirtualBenchParams p = bench_params(c.at("params"));
        const std::string via = c.at("path").get<std::string>();
        std::unique_ptr<BenchInterface> bench;
        if (via == "direct") bench = std::make_unique<VirtualBench>(p);
        else bench = std::make_unique<LoopbackBench>(p, wire_mode_from_string(via));
        bench->connect();
        const BenchSilResult r = bench_sil_demo(*bench, spec, c.at("config").get<std::string>());
        bench->disconnect();
        json ms = json::array(), ps = json::array();
        for (const auto& m : r.measurements)
            ms.push_back({{"id", m.id}, {"duty", m.duty}, {"u_bus", m.u_bus}, {"i_dc", m.i_dc}, {"p_dc", m.p_dc}, {"rpm", m.rpm},
                          {"temp_c", m.temp_c}, {"status", m.status}});
        for (const auto& q : r.predictions)
            ps.push_back({{"id", q.id}, {"duty", q.duty}, {"i_dc", q.i_dc}, {"rpm", q.rpm}, {"u_bus", q.u_bus}, {"temp_c", q.temp_c}, {"p_dc", q.p_dc}});
        cmp(c.at("measurements"), ms, path + "/measurements");
        cmp(c.at("predictions"), ps, path + "/predictions");
        cmp(c.at("rows"), rows_json(r.rows), path + "/rows");
        cmp(c.at("summary"), summary_json(r.summary), path + "/summary");
        cmp(c.at("report"), json(r.report), path + "/report");
    }
    end();

    begin("shadow_demo");
    json prof = json::array();
    for (const auto& s : shadow_demo_profile()) prof.push_back(json::array({s.duration_s, s.throttle}));
    cmp(g_shadow.at("profile"), prof, "shadow_demo/profile");
    k = 0;
    for (const auto& c : g_shadow.at("cases")) {
        const std::string path = "shadow_demo[" + std::to_string(k++) + "]";
        VirtualBench bench(bench_params(c.at("bench")));
        bench.connect();
        if (!c.at("fault").is_null()) bench.inject_fault(c.at("fault").get<std::string>());
        std::vector<double> waits;
        std::function<void(double)> wait;
        if (c.at("with_wait").get<bool>()) wait = [&waits](double dt) { waits.push_back(dt); };
        const ShadowDemoResult r = shadow_demo(bench, D(c, "u_bus"), D(c, "r_source"), D(c, "i_limit"), wait);
        bench.disconnect();
        json sigs = json::array(), rows = json::array();
        for (const auto& s : r.traces)
            sigs.push_back({{"signal", s.signal}, {"unit", s.unit}, {"y_label", s.y_label}, {"real", jv(s.real)}, {"sim", jv(s.sim)},
                            {"graded", s.graded}, {"annotation", s.annotation}});
        for (const auto& row : r.run.rows) rows.push_back(row_shadow_json(row));
        cmp(c.at("t_s"), jv(r.t_s), path + "/t_s");
        cmp(c.at("throttle"), jv(r.throttle), path + "/throttle");
        cmp(c.at("signals"), sigs, path + "/signals");
        cmp(c.at("rows"), rows, path + "/rows");
        cmp(c.at("reason"), json(r.run.reason), path + "/reason");
        cmp(c.at("grade"), summary_json(r.grade), path + "/grade");
        cmp(c.at("wait_calls"), jv(waits), path + "/wait_calls");
    }
    end();
}

// ---------------------------------------------------------------- behaviour the golden file cannot show
void t_behaviour(const std::filesystem::path& tmp) {
    begin("behaviour");
    // the spec of tests/test_validate.py
    const Spec spec = spec_from_text(R"({"_meta": {"id": "SPEC-TEST"}, "requirements": [
        {"id": "REQ-01", "signal": "i_dc", "applies_to": ["A", "B"], "tolerance": {"type": "relative", "value": 0.10}, "falsifies": ["R_phase", "inverter loss model"]},
        {"id": "REQ-04", "signal": "temp_c", "applies_to": ["A", "B"], "tolerance": {"type": "absolute", "value": 5.0}, "falsifies": ["r_thermal"]},
        {"id": "REQ-03", "signal": "u_bus", "applies_to": ["B"], "tolerance": {"type": "relative", "value": 0.02}, "falsifies": ["r_internal"]}]})");
    const std::vector<Record> preds = {{"P1", {{"i_dc", 10.0}, {"temp_c", 30.0}, {"u_bus", 14.8}}},
                                       {"P2", {{"i_dc", 20.0}, {"temp_c", 40.0}, {"u_bus", 14.4}}},
                                       {"P3", {{"i_dc", 30.0}, {"temp_c", 50.0}, {"u_bus", 14.0}}}};
    Json params = Json::object();
    params["k_e"] = 0.0106;
    params["R_phase"] = 0.060;

    // freeze records time and fingerprint, and refuses to overwrite
    const auto path = (tmp / "pred.json").string();
    const Frozen f = freeze(preds, spec, params, path);
    check(f.spec_id == "SPEC-TEST", "freeze/spec_id", f.spec_id);
    check(f.frozen_at.size() == 25 && f.frozen_at.compare(19, 6, "+00:00") == 0 && f.frozen_at[10] == 'T', "freeze/frozen_at", f.frozen_at);
    check(f.model_fingerprint.size() == 16 && f.model_fingerprint == fingerprint(params), "freeze/fingerprint", f.model_fingerprint);
    const Frozen back = load_frozen(path);
    check(back.model_fingerprint == f.model_fingerprint && back.frozen_at == f.frozen_at && back.predictions.size() == 3 &&
              back.predictions[1].values.at("i_dc") == 20.0 && back.parameters == params, "freeze/round trip", "load_frozen differs from freeze");
    std::string msg;
    check(run_name([&] { freeze(preds, spec, params, path); }, &msg) == "FileExistsError" && msg.find("pred.json already exists") == 0,
          "freeze/refuses to overwrite", msg);
    check(run_name([&] { freeze(preds, spec, params, path, true); }).empty(), "freeze/force", "force = true must overwrite");

    // fingerprint: same parameters, same value; any change, another value
    Json p2 = params;
    check(fingerprint(params) == fingerprint(p2), "fingerprint/same", "same parameters, different fingerprint");
    Json q = params;
    q["k_e"] = 0.0110;
    check(fingerprint(q) != fingerprint(params), "fingerprint/changed value", "k_e changed, fingerprint did not");
    q = params;
    q["extra"] = 1;
    check(fingerprint(q) != fingerprint(params), "fingerprint/added key", "a new parameter did not change the fingerprint");
    q = params;
    q.erase("R_phase");
    check(fingerprint(q) != fingerprint(params), "fingerprint/removed key", "a removed parameter did not change the fingerprint");
    q = params;
    q["k_e"] = 0.0106 + 1e-12;
    check(fingerprint(q) != fingerprint(params), "fingerprint/tiny change", "a 1e-12 change did not change the fingerprint");
    q = params;
    q["k_e"] = 0.0106;
    q["R_phase"] = 0.060;
    check(fingerprint(q) == fingerprint(params), "fingerprint/rewritten", "same values written again changed the fingerprint");
    Json swapped = Json::object();      // key order does not matter
    swapped["R_phase"] = 0.060;
    swapped["k_e"] = 0.0106;
    check(fingerprint(swapped) == fingerprint(params), "fingerprint/key order", "key order changed the fingerprint");

    // compare refuses if the model changed since the freeze (and accepts the same model)
    Json tuned = params;
    tuned["R_phase"] = 0.055;
    check(run_name([&] { compare(f, {}, spec, "A", tuned); }, &msg) == "ValueError" && msg.find("model changed") == 0,
          "compare/model changed", msg);
    check(run_name([&] { compare(f, {}, spec, "A", params); }).empty(), "compare/same model", "same parameters were refused");
    check(run_name([&] { compare(f, {}, spec, "A"); }).empty(), "compare/no parameters", "compare without parameters must not check");

    // a perfect measurement passes everything, 3 points x 2 requirements in config A
    const auto rows = compare(f, preds, spec, "A");
    bool all_pass = rows.size() == 6;
    for (const auto& r : rows) all_pass = all_pass && r.verdict == "PASS";
    check(all_pass && summary(rows).verdict == "PASS", "compare/perfect", "perfect measurement did not pass");
    // relative tolerance against the prediction, absolute ignores magnitude
    check(std::fabs(tolerance_of(spec.requirements[0], 20.0) - 2.0) < 1e-12 && std::fabs(tolerance_of(spec.requirements[0], -20.0) - 2.0) < 1e-12 &&
              tolerance_of(spec.requirements[1], 30.0) == 5.0 && tolerance_of(spec.requirements[1], 300.0) == 5.0,
          "tolerance_of", "relative/absolute");
    check(requirements_for(spec, "A").size() == 2 && requirements_for(spec, "B").size() == 3, "requirements_for", "counts");
    // the real spec file is self-consistent
    const Spec real = load_spec(std::string(AETHER_MISSIONS_DIR) + "/spec_1.json");
    bool consistent = real.id == "SPEC-1" && !real.requirements.empty();
    for (const auto& r : real.requirements) {
        consistent = consistent && (r.tolerance.type == "relative" || r.tolerance.type == "absolute") && !r.applies_to.empty() && !r.justification.empty();
        for (const auto& c : r.applies_to) {
            bool known = false;
            for (const auto& cfg : real.configurations) known = known || cfg == c;
            consistent = consistent && known;
        }
    }
    check(consistent, "spec_1 self-consistent", "tolerance type, applies_to or justification");
    end();
}

}  // namespace

int main(int argc, char** argv) {
    const std::string golden_path = argc > 1 ? argv[1] : AETHER_GOLDEN_JSON;
    std::ifstream in(golden_path, std::ios::binary);
    if (!in) {
        std::printf("cannot open %s\n", golden_path.c_str());
        return 1;
    }
    json g;
    try {
        g = json::parse(in);
    } catch (const std::exception& e) {
        std::printf("cannot parse %s: %s\n", golden_path.c_str(), e.what());
        return 1;
    }
    std::printf("golden file %s\n", golden_path.c_str());

    // a folder of our own under the system temp folder, removed again at the end
    const auto tmp = std::filesystem::temp_directory_path() /
                     ("aether_analysis_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(tmp);
    int code = 1;
    try {
        t_builders(g.at("builders"));
        t_figures(g.at("figures"));
        t_capacity(g.at("capacity"));
        t_load_types(g.at("load_types"));
        t_motor_analyser(g.at("motor_analyser"));
        t_inverter_analyser(g.at("inverter_analyser"));
        t_validate(g.at("validate"), tmp);
        t_bench_demos(g.at("bench_sil"), g.at("shadow_demo"));
        t_behaviour(tmp);
        std::printf("compared %ld values, %ld failed\n", g_compared, g_failed);
        std::printf("largest relative difference %.3g at %s\n", g_max_rel, g_max_rel_path.c_str());
        std::printf(g_failed == 0 ? "PASS analysis_golden\n" : "FAIL analysis_golden\n");
        code = g_failed == 0 ? 0 : 1;
    } catch (const std::exception& e) {
        std::printf("test aborted by exception: %s\n", e.what());
    }
    std::error_code ec;
    std::filesystem::remove_all(tmp, ec);
    return code;
}

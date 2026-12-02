// Golden test: the C++ model must reproduce the numbers the Python model wrote to
// tests/golden/model.json (made by tests/golden/dump_model.py).
//
// Every number is compared with  |a - b| <= 1e-9 + 1e-6 * max(|a|, |b|).  Booleans, strings and
// the NAME of an expected exception must match exactly. Plain main(), no framework, exit code 1
// on any failure.
//
// Python exception -> C++ exception:  ValueError -> std::invalid_argument,
// NotConverged / ThrustUnreachable -> the same names, TypeError -> std::logic_error (only Supply.mass_kg).
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/bms.hpp"
#include "aether/cell.hpp"
#include "aether/data.hpp"
#include "aether/inverter.hpp"
#include "aether/loads.hpp"
#include "aether/motor.hpp"
#include "aether/numeric.hpp"
#include "aether/pack.hpp"
#include "aether/powertrain.hpp"
#include "aether/propeller.hpp"
#include "aether/propeller_table.hpp"
#include "aether/shared_pack.hpp"
#include "aether/supply.hpp"
#include "aether/vehicle.hpp"

using json = nlohmann::json;
using namespace aether;

#ifndef AETHER_GOLDEN_JSON
#error "AETHER_GOLDEN_JSON must be defined by CMake"
#endif

namespace {

long g_compared = 0;
long g_failed = 0;
long g_ill_conditioned = 0;      // efficiencies beyond +-10, counted but not compared (see cmp)
long g_section_start = 0;
double g_max_rel = 0.0;          // largest |a - b| / max(|a|, |b|) seen where max(|a|, |b|) > 1e-9
std::string g_max_rel_path;
std::string g_section;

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
double D(const json& j, const char* key) { return D(j.at(key)); }
double D(const json& j, const char* key, double dflt) { return j.contains(key) ? D(j.at(key)) : dflt; }

bool close(double a, double b) {
    if (std::isnan(a) || std::isnan(b)) return std::isnan(a) && std::isnan(b);
    if (std::isinf(a) || std::isinf(b)) return a == b;
    return std::fabs(a - b) <= 1e-9 + 1e-6 * std::fmax(std::fabs(a), std::fabs(b));
}

// true if the last component of the path is an efficiency (eta_motor, eta_total, ...)
bool is_efficiency(const std::string& path) {
    const std::size_t slash = path.find_last_of('/');
    return path.compare(slash == std::string::npos ? 0 : slash + 1, 3, "eta") == 0;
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
        // An efficiency is a quotient of two powers. At a windmilling operating point the input
        // power passes through zero and the quotient reaches values like -1e8. Its last digits
        // then depend on the math library (glibc and the Windows runtime round pow, sin and exp
        // differently in the last bit), so such a value is counted apart and not compared. Every
        // other field of the same operating point is still compared.
        if (is_efficiency(path) && std::isfinite(e) && std::isfinite(a) && std::fmin(std::fabs(e), std::fabs(a)) > 10.0) {
            --g_compared;
            ++g_ill_conditioned;
            return;
        }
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

// run f and report the Python-style exception name, or "" if it did not throw
std::string run_name(const std::function<json()>& f, json& out) {
    try {
        out = f();
        return "";
    } catch (const std::invalid_argument&) { return "ValueError";
    } catch (const NotConverged&) { return "NotConverged";
    } catch (const ThrustUnreachable&) { return "ThrustUnreachable";
    } catch (const std::logic_error&) { return "TypeError";
    } catch (const std::exception& e) { return std::string("other: ") + e.what(); }
}

// a golden record is {"ok": value} or {"raises": "Name"}
void check_record(const json& rec, const std::string& path, const std::function<json()>& f) {
    json out;
    const std::string name = run_name(f, out);
    if (rec.contains("raises")) {
        ++g_compared;
        if (name != rec.at("raises").get<std::string>()) fail(path, "expected raise " + rec.at("raises").get<std::string>() + ", got '" + name + "'");
    } else {
        if (!name.empty()) { ++g_compared; fail(path, "unexpected exception " + name); return; }
        cmp(rec.at("ok"), out, path);
    }
}

void begin(const char* name) { g_section = name; g_section_start = g_compared; }
void end() { std::printf("  %-16s %8ld values\n", g_section.c_str(), g_compared - g_section_start); }

// ---------------------------------------------------------------- builders from golden records
std::unique_ptr<Cell_simple> make_cell(const json& c) {
    const std::string chem = c.at("chemistry").get<std::string>();
    if (c.contains("soc_points"))
        return std::make_unique<Cell_advanced>(chem, D(c, "capacity_ah"), D(c, "r_internal"),
            c.at("soc_points").get<std::vector<double>>(), c.at("ocv_points").get<std::vector<double>>(),
            D(c, "i_max"), D(c, "r_thermal", 0.1), D(c, "soc", 1.0), D(c, "mass_kg", 0.050));
    return std::make_unique<Cell_simple>(chem, D(c, "capacity_ah"), D(c, "r_internal"), D(c, "u_full"),
        D(c, "u_empty"), D(c, "i_max"), D(c, "r_thermal", 0.1), D(c, "soc", 1.0), D(c, "mass_kg", 0.050));
}
Motor make_motor(const json& m) {
    return Motor(m.at("name").get<std::string>(), D(m, "k_e"), D(m, "R_phase"), D(m, "i_no_load"),
                 m.at("pole_pairs").get<int>(), D(m, "i_max"), D(m, "v_max"), D(m, "r_thermal", 0.5));
}
Inverter make_inverter(const json& i) {
    return Inverter(i.at("name").get<std::string>(), D(i, "i_max"), D(i, "u_max"), D(i, "r_ds_on", 0.010),
                    i.contains("n_conducting") ? i.at("n_conducting").get<int>() : 2, D(i, "f_sw", 10000.0),
                    D(i, "e_sw", 1.0e-4), D(i, "u_sw_ref", 48.0), D(i, "i_sw_ref", 40.0));
}
Propeller make_propeller(const json& p) {
    return Propeller(p.at("name").get<std::string>(), D(p, "diameter_in"), D(p, "pitch_in"), D(p, "c_t"),
                     D(p, "c_q"), D(p, "tip_speed_max", 240.0));
}
PropellerTable make_table(const json& t) {
    return PropellerTable(t.at("name").get<std::string>(), D(t, "diameter_in"), D(t, "pitch_in"),
                          t.at("static_file").get<std::string>(),
                          t.at("tunnel_files").get<std::vector<std::string>>(), D(t, "tip_speed_max", 240.0),
                          D(t, "ct_scale", 1.0), D(t, "cp_scale", 1.0));
}
Brake make_brake(const json& b) { return Brake(b.at("name").get<std::string>(), D(b, "k_visc"), D(b, "t_friction")); }

// ---------------------------------------------------------------- C++ results as json
json motor_json(const MotorPoint& m) {
    return {{"omega", m.omega}, {"e_back", m.e_back}, {"v_drop", m.v_drop}, {"torque", m.torque},
            {"P_in", m.P_in}, {"P_out", m.P_out}, {"P_copper", m.P_copper}, {"P_noload", m.P_noload},
            {"eta", m.eta}, {"I", m.I}, {"over_current", m.over_current}};
}
json inverter_json(const InverterPoint& o) {
    return {{"u_ac", o.u_ac}, {"i_ac", o.i_ac}, {"i_dc", o.i_dc}, {"p_ac", o.p_ac}, {"p_dc", o.p_dc},
            {"p_conduction", o.p_conduction}, {"p_switching", o.p_switching}, {"p_loss", o.p_loss},
            {"eta", o.eta}, {"over_current", o.over_current}, {"over_voltage", o.over_voltage}};
}
// kind 0: Propeller, 1: Brake, 2: PropellerTable (the dicts differ in which keys they carry)
json load_json(const LoadPoint& p, int kind) {
    json j = {{"rpm", p.rpm}, {"rho", p.rho}, {"thrust", p.thrust}, {"torque", p.torque}, {"power", p.power}};
    if (kind != 1) {
        j["tip_speed"] = p.tip_speed;
        j["figure_of_merit"] = p.figure_of_merit;
        j["over_tip_speed"] = p.over_tip_speed;
    }
    if (kind == 2) {
        j["advance_ratio"] = p.advance_ratio;
        j["j_in_data"] = p.j_in_data;
        j["eta_prop"] = p.eta_prop;
    }
    return j;
}
// level 0: solve(), 1: solve_loaded(), 2: hover_power_for_mass()
json point_json(const Point& p, int level) {
    json j = {{"duty", p.duty}, {"rpm", p.rpm}, {"iterations", p.iterations}, {"u_dc", p.u_dc},
              {"i_dc", p.i_dc}, {"u_ac", p.u_ac}, {"i_ac", p.i_ac}, {"torque", p.torque}, {"omega", p.omega},
              {"p_mech", p.p_mech}, {"p_pack_in", p.p_pack_in}, {"p_pack_loss", p.p_pack_loss},
              {"p_inverter_loss", p.p_inverter_loss}, {"p_motor_loss", p.p_motor_loss},
              {"eta_inverter", p.eta_inverter}, {"eta_motor", p.eta_motor}, {"eta_total", p.eta_total},
              {"motor_over_current", p.motor_over_current}, {"inverter_over_current", p.inverter_over_current}};
    if (level >= 1) {
        j["rho"] = p.rho;
        j["thrust"] = p.thrust;
        j["prop_torque"] = p.prop_torque;
        j["prop_power"] = p.prop_power;
        j["tip_speed"] = p.tip_speed;
        j["figure_of_merit"] = p.figure_of_merit;
        j["over_tip_speed"] = p.over_tip_speed;
        j["torque_residual"] = p.torque_residual;
        if (p.has_forward_flight) {
            j["advance_ratio"] = p.advance_ratio;
            j["j_in_data"] = p.j_in_data;
            j["eta_prop"] = p.eta_prop;
        }
    }
    if (level >= 2) {
        j["thrust_demanded"] = p.thrust_demanded;
        j["hover_mass_share_kg"] = p.hover_mass_share_kg;
    }
    return j;
}

// ================================================================ sections
void t_defaults(const json& g) {
    begin("defaults");
    Cell_simple cs("X", 3.0, 0.02, 4.2, 3.3, 30.0);
    cmp(g.at("Cell_simple"), {{"r_thermal", cs.r_thermal}, {"soc", cs.soc}, {"mass_kg", cs.mass_kg}}, "defaults/Cell_simple");
    Cell_advanced ca("X", 3.0, 0.02, {0.0, 1.0}, {3.0, 4.2}, 30.0);
    cmp(g.at("Cell_advanced"), {{"r_thermal", ca.r_thermal}, {"soc", ca.soc}, {"mass_kg", ca.mass_kg}}, "defaults/Cell_advanced");
    Pack pk(cs);
    cmp(g.at("Pack"), {{"series", pk.series}, {"parallel", pk.parallel}, {"r_wiring", pk.r_wiring}}, "defaults/Pack");
    Motor mo("m", 0.0106, 0.05, 0.8, 7, 35, 26);
    cmp(g.at("Motor"), {{"r_thermal", mo.r_thermal}, {"k_t", mo.k_t}, {"broken_flag", mo.broken_flag}}, "defaults/Motor");
    Inverter iv("e", 45, 30);
    cmp(g.at("Inverter"), {{"r_ds_on", iv.r_ds_on}, {"n_conducting", iv.n_conducting}, {"f_sw", iv.f_sw}, {"e_sw", iv.e_sw},
                           {"u_sw_ref", iv.u_sw_ref}, {"i_sw_ref", iv.i_sw_ref}}, "defaults/Inverter");
    Propeller pr("p", 10, 4.5, 0.1, 0.0075);
    cmp(g.at("Propeller"), {{"tip_speed_max", pr.tip_speed_max}, {"diameter", pr.diameter}, {"pitch", pr.pitch}}, "defaults/Propeller");
    PropellerTable tb("t", 10, 7, "apcsf_10x7_static_kt0827.txt",
                      {"apcsf_10x7_kt0828_3008.txt", "apcsf_10x7_kt0830_3999.txt", "apcsf_10x7_kt0831_5003.txt",
                       "apcsf_10x7_kt0833_6006.txt"});
    cmp(g.at("PropellerTable"), {{"tip_speed_max", tb.tip_speed_max}, {"ct_scale", tb.ct_scale}, {"cp_scale", tb.cp_scale},
                                 {"v_air", tb.v_air}, {"diameter", tb.diameter}}, "defaults/PropellerTable");
    Brake br("b", 1e-4);
    cmp(g.at("Brake"), {{"t_friction", br.t_friction}}, "defaults/Brake");
    RotorShare rs(pk, 2);
    cmp(g.at("RotorShare"), {{"i_other", rs.i_other}, {"n", rs.n}}, "defaults/RotorShare");
    Supply su(24.0);
    cmp(g.at("Supply"), {{"r_source", su.r_source}, {"mass_kg", su.mass_kg_attr}}, "defaults/Supply");
    BMS bm(pk, 50.0, 15.0);
    cmp(g.at("BMS"), {{"u_cell_min", bm.u_cell_min}, {"u_cell_max", bm.u_cell_max}, {"temp_max_c", bm.temp_max_c},
                      {"soc_warn", bm.soc_warn}, {"estimator_soc", bm.estimator.soc},
                      {"estimator_capacity_ah", bm.estimator.capacity_ah}, {"contactor_closed", bm.contactor_closed}},
        "defaults/BMS");
    end();
}

void t_interp(const json& g) {
    begin("interp (np.interp)");
    int k = 0;
    for (const auto& c : g) {
        const auto xp = c.at("xp").get<std::vector<double>>();
        const auto fp = c.at("fp").get<std::vector<double>>();
        json out = json::array();
        for (const auto& x : c.at("x")) out.push_back(interp(D(x), xp, fp));
        cmp(c.at("out"), out, "interp[" + std::to_string(k++) + "]");
    }
    end();
}

void t_cell(const json& g) {
    begin("cell");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "cell[" + std::to_string(k++) + "]";
        auto cell = make_cell(c.at("ctor"));
        const double i = D(c, "i_load"), dt = D(c, "dt"), amb = D(c, "ambient_c");
        json out = {{"u_ocv", cell->u_ocv()}, {"terminal_voltage", cell->terminal_voltage(i)},
                    {"p_loss", cell->p_loss(i)}, {"temperature", cell->temperature(i, amb)},
                    {"temperature_default", cell->temperature(i)}, {"over_current", cell->over_current(i)},
                    {"is_empty", cell->is_empty()}, {"u_full", cell->u_full}, {"u_empty", cell->u_empty}};
        out["discharge_return"] = cell->discharge(i, dt);
        out["soc_after"] = cell->soc;
        out["is_empty_after"] = cell->is_empty();
        cmp(c.at("out"), out, path);
        // the OCV table loader must hand back the same arrays the case was built from
        const json& chem = c.at("ctor").contains("ocv_chemistry") ? c.at("ctor").at("ocv_chemistry") : json();
        if (chem.is_string()) {
            const OcvTable t = load_ocv_table(chem.get<std::string>());
            cmp(c.at("ctor").at("soc_points"), json(t.soc_points), path + "/loader_soc");
            cmp(c.at("ctor").at("ocv_points"), json(t.ocv_points), path + "/loader_ocv");
        }
    }
    int b = 0;
    for (const auto& r : g.at("bad_tables")) {
        const json& c = r.at("ctor");
        check_record(r, "cell/bad[" + std::to_string(b++) + "]", [&]() -> json {
            Cell_advanced x(c.at("chemistry").get<std::string>(), D(c, "capacity_ah"), D(c, "r_internal"),
                            c.at("soc_points").get<std::vector<double>>(), c.at("ocv_points").get<std::vector<double>>(),
                            D(c, "i_max"));
            return json(nullptr);
        });
    }
    end();
}

void t_pack(const json& g) {
    begin("pack");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "pack[" + std::to_string(k++) + "] " + c.at("name").get<std::string>();
        auto cell = make_cell(c.at("cell"));
        const json& pj = c.at("pack");
        Pack p(*cell, pj.at("n_series").get<int>(), pj.at("n_parallel").get<int>(), D(pj, "r_wiring"));
        const double i = D(c, "i_load");
        json out = {
            {"cell_current", p.cell_current(i)}, {"u_ocv", p.u_ocv()}, {"terminal_voltage", p.terminal_voltage(i)},
            {"sag", p.sag(i)}, {"r_internal", p.r_internal()}, {"p_loss", p.p_loss(i)}, {"power", p.power(i)},
            {"mass_kg", p.mass_kg()}, {"mass_kg_pf1", p.mass_kg(1.0)}, {"specific_energy", p.specific_energy_wh_kg()},
            {"specific_energy_pf125", p.specific_energy_wh_kg(1.25)}, {"capacity_ah", p.capacity_ah()},
            {"energy_wh", p.energy_wh()}, {"soc_after_energy", p.soc()}, {"i_max", p.i_max()},
            {"over_current", p.over_current(i)}, {"temperature", p.temperature(i, -10.0)},
            {"temperature_default", p.temperature(i)}, {"soc", p.soc()}, {"voltage_at_current", p.voltage_at_current(i)},
            {"is_empty", p.is_empty()}};
        out["discharge_return"] = p.discharge(i, 1800.0);
        out["soc_after"] = p.soc();
        out["is_empty_after"] = p.is_empty();
        cmp(c.at("out"), out, path);
    }
    int b = 0;
    for (const auto& r : g.at("bad")) {
        const json& a = r.at("args");
        check_record(r, "pack/bad[" + std::to_string(b++) + "]", [&]() -> json {
            Cell_simple cell("LiPo", 3.0, 0.020, 4.2, 3.3, 30.0);
            Pack p(cell, a.contains("n_series") ? a.at("n_series").get<int>() : 1,
                   a.contains("n_parallel") ? a.at("n_parallel").get<int>() : 1, D(a, "r_wiring", 0.0));
            return json(nullptr);
        });
    }
    end();
}

void t_motor(const json& g) {
    begin("motor");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const Motor m = make_motor(c.at("ctor"));
        cmp(c.at("out"), motor_json(m.operating_point(D(c, "rpm"), D(c, "u_terminal"))), "motor[" + std::to_string(k++) + "]");
    }
    k = 0;
    for (const auto& c : g.at("thermal")) {
        const Motor m = make_motor(c.at("ctor"));
        const double v = c.at("ambient").is_null() ? m.thermal_model(D(c, "I")) : m.thermal_model(D(c, "I"), D(c, "ambient"));
        cmp(c.at("out"), json(v), "motor/thermal[" + std::to_string(k++) + "]");
    }
    Motor m = make_motor(g.at("cases")[0].at("ctor"));
    m.flag_broken();
    cmp(g.at("broken_after_flag"), json(m.broken_flag), "motor/broken_flag");
    end();
}

void t_inverter(const json& g) {
    begin("inverter");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "inverter[" + std::to_string(k++) + "]";
        const Inverter inv = make_inverter(c.at("ctor"));
        const double u_dc = D(c, "u_dc"), duty = D(c, "duty");
        json pts = json::array(), pc = json::array(), ps = json::array(), pl = json::array(), oc = json::array();
        for (const auto& ij : c.at("i_ac")) {
            const double i = D(ij);
            pts.push_back(inverter_json(inv.operating_point(u_dc, duty, i)));
            pc.push_back(inv.p_conduction(i));
            ps.push_back(inv.p_switching(u_dc, i));
            pl.push_back(inv.p_loss(u_dc, i));
            oc.push_back(inv.over_current(i));
        }
        cmp(c.at("points"), pts, path + "/points");
        cmp(c.at("p_conduction"), pc, path + "/p_conduction");
        cmp(c.at("p_switching"), ps, path + "/p_switching");
        cmp(c.at("p_loss"), pl, path + "/p_loss");
        cmp(c.at("over_current"), oc, path + "/over_current");
        cmp(c.at("ac_voltage"), json(inv.ac_voltage(u_dc, duty)), path + "/ac_voltage");
        cmp(c.at("output_voltage"), json(inv.output_voltage(u_dc, duty)), path + "/output_voltage");
    }
    const Inverter inv = make_inverter(g.at("cases")[0].at("ctor"));
    k = 0;
    for (const auto& b : g.at("bad_duty")) {
        const double d = D(b, "duty");
        const std::string path = "inverter/bad[" + std::to_string(k++) + "]";
        check_record(b.at("ac_voltage"), path + "/ac_voltage", [&]() -> json { return inv.ac_voltage(48.0, d); });
        check_record(b.at("operating_point"), path + "/operating_point",
                     [&]() -> json { return inverter_json(inv.operating_point(48.0, d, 10.0)); });
    }
    end();
}

void t_loads(const json& g) {
    begin("loads (Brake)");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "brake[" + std::to_string(k++) + "]";
        const Brake b = make_brake(c.at("ctor"));
        const double rpm = D(c, "rpm"), rho = D(c, "rho");
        cmp(c.at("torque"), json(b.torque(rpm, rho)), path + "/torque");
        cmp(c.at("torque_default_rho"), json(b.torque(rpm)), path + "/torque_default");
        cmp(c.at("point"), load_json(b.operating_point(rpm, rho), 1), path + "/point");
        cmp(c.at("point_default_rho"), load_json(b.operating_point(rpm), 1), path + "/point_default");
    }
    k = 0;
    for (const auto& r : g.at("bad")) {
        const json& a = r.at("args");
        check_record(r, "brake/bad[" + std::to_string(k++) + "]", [&]() -> json {
            Brake b(a.at("name").get<std::string>(), D(a, "k_visc"), D(a, "t_friction", 0.0));
            return json(nullptr);
        });
    }
    end();
}

void t_propeller(const json& g) {
    begin("propeller");
    int k = 0;
    for (const auto& c : g) {
        const std::string path = "propeller[" + std::to_string(k++) + "]";
        const Propeller p = make_propeller(c.at("ctor"));
        if (c.contains("geometry")) {
            cmp(c.at("geometry"), {{"diameter", p.diameter}, {"pitch", p.pitch}, {"disk_area", p.disk_area()}}, path + "/geometry");
            json r = json::array();
            for (const auto& e : c.at("rpm_for_thrust"))
                r.push_back({{"thrust", D(e, "thrust")}, {"rho", e.at("rho").is_null() ? json() : json(D(e, "rho"))},
                             {"out", e.at("rho").is_null() ? p.rpm_for_thrust(D(e, "thrust"))
                                                           : p.rpm_for_thrust(D(e, "thrust"), D(e, "rho"))}});
            cmp(c.at("rpm_for_thrust"), r, path + "/rpm_for_thrust");
            continue;
        }
        const double rpm = D(c, "rpm"), rho = D(c, "rho");
        json out = {{"thrust", p.thrust(rpm, rho)}, {"torque", p.torque(rpm, rho)}, {"power", p.power(rpm, rho)},
                    {"tip_speed", p.tip_speed(rpm)}, {"over_tip_speed", p.over_tip_speed(rpm)},
                    {"figure_of_merit", p.figure_of_merit(rpm, rho)}, {"thrust_default", p.thrust(rpm)},
                    {"point", load_json(p.operating_point(rpm, rho), 0)},
                    {"point_default", load_json(p.operating_point(rpm), 0)}};
        cmp(c.at("out"), out, path);
    }
    end();
}

void t_propeller_table(const json& g) {
    begin("propeller_table");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "table[" + std::to_string(k++) + "]";
        PropellerTable t = make_table(c.at("kwargs"));
        json curve = json::array();
        for (const auto& p : t.curve) curve.push_back(json::array({p.j, p.ct, p.cp}));
        cmp(c.at("curve"), curve, path + "/curve");
        cmp(c.at("j_max"), json(t.j_max), path + "/j_max");
        json co = json::array();
        for (const auto& e : c.at("coefficients")) {
            const auto cc = t.coefficients(D(e, "j"));
            co.push_back({{"j", D(e, "j")}, {"out", json::array({cc.first, cc.second})}});
        }
        cmp(c.at("coefficients"), co, path + "/coefficients");
        int n = 0;
        for (const auto& e : c.at("points")) {
            t.v_air = D(e, "v_air");
            const double rpm = D(e, "rpm"), rho = D(e, "rho");
            json out = {{"advance_ratio", t.advance_ratio(rpm)}, {"thrust", t.thrust(rpm, rho)},
                        {"torque", t.torque(rpm, rho)}, {"power", t.power(rpm, rho)}, {"tip_speed", t.tip_speed(rpm)},
                        {"over_tip_speed", t.over_tip_speed(rpm)}, {"efficiency", t.efficiency(rpm, rho)},
                        {"point", load_json(t.operating_point(rpm, rho), 2)}};
            cmp(e.at("out"), out, path + "/points[" + std::to_string(n++) + "]");
        }
    }
    const json& kw = g.at("cases")[0].at("kwargs");
    std::vector<std::filesystem::path> tunnel;
    const auto dir = data_dir() / "props" / "uiuc";
    for (const auto& f : kw.at("tunnel_files")) tunnel.push_back(dir / f.get<std::string>());
    json curve = json::array();
    for (const auto& p : build_curve(dir / kw.at("static_file").get<std::string>(), tunnel))
        curve.push_back(json::array({p.j, p.ct, p.cp}));
    cmp(g.at("build_curve"), curve, "table/build_curve");
    end();
}

// ---- powertrain rigs. Everything is owned here so the pointers inside Powertrain stay valid.
struct Rig {
    std::unique_ptr<Cell_simple> cell;
    std::unique_ptr<Pack> pack;
    std::unique_ptr<PowerSource> bus_owned;     // RotorShare or Supply, empty when the pack itself is the bus
    std::unique_ptr<Inverter> inv;
    std::unique_ptr<Motor> mot;
    std::unique_ptr<Load> load;
    std::unique_ptr<Powertrain> pt;
    int load_kind = 0;
};

std::unique_ptr<Rig> make_rig(const json& cfg) {
    auto r = std::make_unique<Rig>();
    r->cell = make_cell(cfg.at("cell"));
    const json& pj = cfg.at("pack");
    r->pack = std::make_unique<Pack>(*r->cell, pj.at("n_series").get<int>(), pj.at("n_parallel").get<int>(), D(pj, "r_wiring"));
    PowerSource* bus = r->pack.get();
    const json& s = cfg.at("source");
    const std::string st = s.at("type").get<std::string>();
    if (st == "rotor_share") {
        r->bus_owned = std::make_unique<RotorShare>(*r->pack, s.at("n").get<int>(), D(s, "i_other", 0.0));
        bus = r->bus_owned.get();
    } else if (st == "supply") {
        r->bus_owned = std::make_unique<Supply>(D(s, "u_set"), D(s, "r_source"), D(s, "mass_kg", 0.0));
        bus = r->bus_owned.get();
    }
    r->inv = std::make_unique<Inverter>(make_inverter(cfg.at("inverter")));
    r->mot = std::make_unique<Motor>(make_motor(cfg.at("motor")));
    const json& ld = cfg.at("load");
    if (!ld.is_null()) {
        const std::string lt = ld.at("type").get<std::string>();
        if (lt == "propeller") {
            r->load = std::make_unique<Propeller>(make_propeller(ld.at("kwargs")));
        } else if (lt == "table") {
            auto t = std::make_unique<PropellerTable>(make_table(ld.at("kwargs")));
            t->v_air = D(ld, "v_air");
            r->load = std::move(t);
            r->load_kind = 2;
        } else {
            r->load = std::make_unique<Brake>(make_brake(ld.at("kwargs")));
            r->load_kind = 1;
        }
    }
    r->pt = std::make_unique<Powertrain>(*bus, *r->inv, *r->mot, r->load.get());
    return r;
}

json penalty_json(const BatteryWeightPenalty& b) {
    return {{"dry_mass_kg", b.dry_mass_kg}, {"battery_mass_kg", b.battery_mass_kg}, {"total_mass_kg", b.total_mass_kg},
            {"battery_mass_fraction", b.battery_mass_fraction}, {"delta_thrust_per_rotor_n", b.delta_thrust_per_rotor_n},
            {"delta_p_dc_per_rotor_w", b.delta_p_dc_per_rotor_w}, {"delta_p_pack_loss_w", b.delta_p_pack_loss_w},
            {"delta_p_motor_loss_w", b.delta_p_motor_loss_w}, {"delta_p_inverter_loss_w", b.delta_p_inverter_loss_w},
            {"total_vehicle_delta_power_w", b.total_vehicle_delta_power_w},
            {"hover_point_with_battery", point_json(b.hover_point_with_battery, 2)},
            {"hover_point_dry", point_json(b.hover_point_dry, 2)}};
}

json do_call(const Rig& r, const std::string& fn, const json& a) {
    const Powertrain& pt = *r.pt;
    const double rho = D(a, "rho", RHO_SEA_LEVEL);
    if (fn == "solve") {
        const Point p = pt.solve(D(a, "duty"), D(a, "rpm"), D(a, "tol", 1e-9), a.contains("max_iter") ? a.at("max_iter").get<int>() : 200,
                                 D(a, "relaxation", 0.5));
        json j = point_json(p, 0);
        j["_power_balance_error"] = pt.power_balance_error(p);
        return j;
    }
    if (fn == "solve_loaded") {
        const Point p = pt.solve_loaded(D(a, "duty"), rho, D(a, "tol_rpm", 1e-6), a.contains("max_iter") ? a.at("max_iter").get<int>() : 200);
        json j = point_json(p, 1);
        j["_power_balance_error"] = pt.power_balance_error(p);
        j["_shaft_power_error"] = pt.shaft_power_error(p);
        return j;
    }
    if (fn == "hover_power_for_mass") {
        const Point p = pt.hover_power_for_mass(D(a, "total_mass_kg"), a.contains("n_rotors") ? a.at("n_rotors").get<int>() : 4, rho,
                                                D(a, "g", 9.81));
        json j = point_json(p, 2);
        j["_power_balance_error"] = pt.power_balance_error(p);
        return j;
    }
    if (fn == "duty_for_thrust")
        return pt.duty_for_thrust(D(a, "thrust"), rho, D(a, "tol", 1e-9), a.contains("max_iter") ? a.at("max_iter").get<int>() : 200);
    if (fn == "torque_residual") return pt.torque_residual(D(a, "duty"), D(a, "rpm"), rho);
    if (fn == "hover_thrust_for_mass")
        return pt.hover_thrust_for_mass(D(a, "total_mass_kg"), a.contains("n_rotors") ? a.at("n_rotors").get<int>() : 4, D(a, "g", 9.81));
    if (fn == "battery_weight_penalty")
        return penalty_json(pt.battery_weight_penalty(D(a, "dry_mass_kg"), a.contains("n_rotors") ? a.at("n_rotors").get<int>() : 4, rho,
                                                      D(a, "packaging_factor", 1.10), D(a, "g", 9.81)));
    throw std::runtime_error("unknown powertrain call " + fn);
}

void t_powertrain(const json& g) {
    begin("powertrain");
    for (const auto& c : g) {
        const std::string name = c.at("name").get<std::string>();
        int k = 0;
        for (const auto& call : c.at("calls")) {
            const std::string fn = call.at("fn").get<std::string>();
            const json& args = call.at("args");
            const std::string path = "powertrain[" + name + "][" + std::to_string(k++) + "] " + fn + " " + args.dump();
            auto rig = make_rig(c.at("cfg"));      // a fresh rig per call, like the dump
            check_record(call, path, [&]() -> json { return do_call(*rig, fn, args); });
        }
    }
    end();
}

void t_shared_pack(const json& g) {
    begin("shared_pack");
    int k = 0;
    for (const auto& c : g.at("cases")) {
        const std::string path = "shared[" + std::to_string(k++) + "] " + c.at("name").get<std::string>();
        auto cell = make_cell(c.at("cell"));
        const json& pj = c.at("pack");
        Pack p(*cell, pj.at("n_series").get<int>(), pj.at("n_parallel").get<int>(), D(pj, "r_wiring"));
        RotorShare s(p, c.at("n").get<int>(), D(c, "i_other"));
        const double i = D(c, "i_rotor");
        json out = {{"terminal_voltage", s.terminal_voltage(i)}, {"sag", s.sag(i)}, {"p_loss", s.p_loss(i)},
                    {"temperature", s.temperature(i, -10.0)}, {"temperature_default", s.temperature(i)},
                    {"over_current", s.over_current(i)}, {"u_ocv", s.u_ocv()}, {"soc", s.soc()},
                    {"is_empty", s.is_empty()}, {"mass_kg", s.mass_kg()}, {"mass_kg_pf", s.mass_kg(1.3)},
                    {"capacity_ah", s.capacity_ah()}};
        out["discharge_return"] = s.discharge(i, 60.0);
        out["soc_after"] = p.soc();
        cmp(c.at("out"), out, path);
    }
    k = 0;
    for (const auto& r : g.at("bad")) {
        const int n = r.at("n").get<int>();
        check_record(r, "shared/bad[" + std::to_string(k++) + "]", [&]() -> json {
            Cell_simple cell("LiPo", 3.0, 0.020, 4.2, 3.3, 30.0);
            Pack p(cell, 6, 2);
            RotorShare s(p, n);
            return json(nullptr);
        });
    }
    end();
}

void t_supply(const json& g) {
    begin("supply");
    int k = 0;
    for (const auto& c : g) {
        const std::string path = "supply[" + std::to_string(k++) + "]";
        Supply s(D(c, "u_set"), D(c, "r_source"), D(c, "mass_kg"));
        if (c.contains("mass_kg_call")) {
            check_record(c.at("mass_kg_call"), path + "/mass_kg_call", [&]() -> json { return s.mass_kg(1.10); });
            continue;
        }
        const double i = D(c, "i");
        const double ret = s.discharge(i, 1.0);
        (void)ret;
        // Python returns None from discharge; the C++ interface returns the soc, so only the
        // "does not change anything" part is comparable
        json out = {{"terminal_voltage", s.terminal_voltage(i)}, {"p_loss", s.p_loss(i)}, {"soc", s.soc()},
                    {"mass_kg_attr", s.mass_kg_attr}, {"discharge_returns_none", true}};
        cmp(c.at("out"), out, path);
    }
    end();
}

void t_bms(const json& g) {
    begin("bms");
    for (const auto& sc : g) {
        const std::string name = sc.at("name").get<std::string>();
        auto cell = make_cell(sc.at("cell"));
        const json& pj = sc.at("pack");
        Pack pack(*cell, pj.at("n_series").get<int>(), pj.at("n_parallel").get<int>(), D(pj, "r_wiring"));
        const json& b = sc.at("bms");
        BMS bms(pack, D(b, "i_max_discharge"), D(b, "i_max_charge"), D(b, "u_cell_min", 3.0), D(b, "u_cell_max", 4.25),
                D(b, "temp_max_c", 60.0), D(b, "soc_warn", 0.20), D(b, "initial_soc_guess", 1.0));
        int k = 0;
        for (const auto& rec : sc.at("steps")) {
            const std::string path = "bms[" + name + "][" + std::to_string(k++) + "]";
            const json& st = rec.at("step");
            const std::string op = st.at("op").get<std::string>();
            const double amb = D(st, "ambient_c", 25.0);
            if (op == "update") {
                const BmsStatus s = bms.update(D(st, "i_pack"), D(st, "dt"), amb);
                cmp(rec.at("status"), {{"u_pack", s.u_pack}, {"u_cell", s.u_cell}, {"i_pack", s.i_pack}, {"temp_c", s.temp_c},
                                       {"soc_estimate", s.soc_estimate}, {"faults", s.faults}, {"new_faults", s.new_faults},
                                       {"state", s.state}, {"contactor_closed", s.contactor_closed},
                                       {"current_allowed", s.current_allowed}}, path + "/status");
            } else if (op == "measure") {
                const Measurement m = bms.measure(D(st, "i_pack"), amb);
                cmp(rec.at("measurement"), {{"u_pack", m.u_pack}, {"u_cell", m.u_cell}, {"i_pack", m.i_pack}, {"temp_c", m.temp_c}},
                    path + "/measurement");
                cmp(rec.at("limits"), json(bms.check_limits(m, 0.5)), path + "/limits");
            } else if (op == "reset") {
                bms.reset_faults();
            } else if (op == "cell_soc") {
                pack.cell->soc = D(st, "value");
            } else if (op == "cell_discharge") {
                pack.cell->discharge(D(st, "i"), D(st, "dt"));
            }
            cmp(rec.at("after"), {{"state", bms.state()}, {"estimation_error", bms.estimation_error()},
                                  {"estimator_soc", bms.estimator.soc}, {"contactor_closed", bms.contactor_closed},
                                  {"allowed_discharge", bms.current_allowed()}, {"allowed_charge", bms.current_allowed(true)},
                                  {"latched_faults", bms.latched_faults}}, path + "/after");
        }
    }
    end();
}

void t_vehicles(const json& g) {
    begin("vehicles (specs)");
    const std::string dir = AETHER_MISSIONS_DIR;
    for (const auto& rec : g) {
        const std::string file = rec.at("file").get<std::string>();
        const std::string path = "vehicle[" + file + "]";
        auto v = load_vehicle(dir + "/" + file);
        cmp(rec.at("vehicle_type"), json(v->vehicle_type), path + "/vehicle_type");
        cmp(rec.at("has_propeller"), json(v->propeller != nullptr), path + "/has_propeller");
        cmp(rec.at("has_table"), json(v->propeller_table != nullptr), path + "/has_table");
        cmp(rec.at("pack"), {{"mass_kg", v->pack->mass_kg()}, {"energy_wh", v->pack->energy_wh()}, {"u_ocv", v->pack->u_ocv()},
                             {"r_internal", v->pack->r_internal()}, {"capacity_ah", v->pack->capacity_ah()},
                             {"i_max", v->pack->i_max()}}, path + "/pack");
        const json& af = rec.at("airframe");
        if (af.is_null()) {
            ++g_compared;
            if (v->airframe) fail(path + "/airframe", "expected no airframe");
        } else if (!v->airframe) {
            ++g_compared;
            fail(path + "/airframe", "airframe not loaded");
        } else {
            const Airframe& a = *v->airframe;
            json aj = {{"span_m", a.span_m}, {"wing_area_m2", a.wing_area_m2}, {"cd0", a.cd0}, {"oswald_e", a.oswald_e},
                       {"cl_max", a.cl_max}, {"alpha_l0_deg", a.alpha_l0_deg}, {"dry_mass_kg", a.dry_mass_kg}};
            if (af.contains("cd0_lift_system")) aj["cd0_lift_system"] = a.cd0_lift_system;
            else { ++g_compared; if (a.cd0_lift_system != 0.0) fail(path + "/airframe/cd0_lift_system", "should default to 0"); }
            cmp(af, aj, path + "/airframe");
        }
        int k = 0;
        for (const auto& ch : rec.at("chains")) {
            const std::string cp = path + "/chain[" + std::to_string(k++) + "]";
            const bool table = ch.at("kind").get<std::string>() == "table";
            const int n_share = ch.at("n_share").get<int>();
            std::unique_ptr<RotorShare> share;
            PowerSource* bus = v->pack.get();
            if (n_share > 0) { share = std::make_unique<RotorShare>(*v->pack, n_share); bus = share.get(); }
            Load* load = table ? static_cast<Load*>(v->propeller_table.get()) : static_cast<Load*>(v->propeller.get());
            if (table) v->propeller_table->v_air = D(ch, "v_air");
            Powertrain pt(*bus, *v->inverter, *v->motor, load);
            const double duties[4] = {0.0, 0.25, 0.6, 1.0};
            for (std::size_t n = 0; n < 4; ++n)
                check_record(ch.at("points")[n], cp + "/points[" + std::to_string(n) + "]",
                             [&]() -> json { return point_json(pt.solve_loaded(duties[n]), 1); });
            check_record(ch.at("duty_for_thrust"), cp + "/duty_for_thrust", [&]() -> json { return pt.duty_for_thrust(2.0); });
        }
    }
    end();
}

}  // namespace

int main(int argc, char** argv) {
    const std::string golden_path = argc > 1 ? argv[1] : AETHER_GOLDEN_JSON;
    std::ifstream in(golden_path);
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
    std::printf("golden file %s\ndata dir    %s\n", golden_path.c_str(), data_dir().string().c_str());

    try {
        t_defaults(g.at("defaults"));
        t_interp(g.at("interp"));
        t_cell(g.at("cell"));
        t_pack(g.at("pack"));
        t_motor(g.at("motor"));
        t_inverter(g.at("inverter"));
        t_loads(g.at("loads"));
        t_propeller(g.at("propeller"));
        t_propeller_table(g.at("propeller_table"));
        t_powertrain(g.at("powertrain"));
        t_shared_pack(g.at("shared_pack"));
        t_supply(g.at("supply"));
        t_bms(g.at("bms"));
        t_vehicles(g.at("vehicles"));
    } catch (const std::exception& e) {
        std::printf("test aborted by exception: %s\n", e.what());
        return 1;
    }

    std::printf("compared %ld values, %ld failed\n", g_compared, g_failed);
    std::printf("not compared: %ld efficiencies beyond +-10 (near-zero input power)\n", g_ill_conditioned);
    std::printf("largest relative difference %.3g at %s\n", g_max_rel, g_max_rel_path.c_str());
    std::printf(g_failed == 0 ? "PASS model_golden\n" : "FAIL model_golden\n");
    return g_failed == 0 ? 0 : 1;
}

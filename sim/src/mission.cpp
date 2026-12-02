#include "aether/mission.hpp"

#include <charconv>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <fstream>
#include <stdexcept>

#include "aether/powertrain.hpp"

namespace aether {

using json = nlohmann::json;

std::string strf(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    return buf;
}

namespace {

int whole_number(const json& j, const char* key, int dflt) {
    if (!j.contains(key)) return dflt;
    const double v = j.at(key).get<double>();
    if (std::floor(v) != v)
        throw std::invalid_argument(std::string(key) + " must be a positive integer, got " +
                                    std::to_string(v));
    return static_cast<int>(v);
}

// a JSON number the way Python's f-string prints it: 3.0 -> "3.0", 3 -> "3", 0.5 -> "0.5"
// simplification: shortest round-trip digits like repr(), but no exponent form for very large
//   or very small numbers (Python switches to 1e+16 style there). Cell capacities do not get near.
std::string py_number(const json& j) {
    if (j.is_number_integer()) return std::to_string(j.get<long long>());
    char buf[64];
    const auto r = std::to_chars(buf, buf + sizeof buf, j.get<double>());
    std::string s(buf, r.ptr);
    if (s.find_first_of(".eni") == std::string::npos) s += ".0";
    return s;
}

}  // namespace

Airframe airframe_from_json(const json& a) {
    Airframe af;
    af.span_m = a.at("span_m").get<double>();
    af.wing_area_m2 = a.at("wing_area_m2").get<double>();
    af.cd0 = a.at("cd0").get<double>();
    af.cd0_lift_system = a.value("cd0_lift_system", 0.0);
    af.oswald_e = a.at("oswald_e").get<double>();
    af.cl_max = a.at("cl_max").get<double>();
    af.alpha_l0_deg = a.at("alpha_l0_deg").get<double>();
    af.dry_mass_kg = a.at("dry_mass_kg").get<double>();
    return af;
}

std::unique_ptr<Vehicle> build_vehicle(const json& s) {
    auto v = std::make_unique<Vehicle>();
    if (s.contains("_meta")) v->vehicle_type = s.at("_meta").value("vehicle_type", "");

    const json& c = s.at("cell");
    v->cell = std::make_unique<Cell_simple>(
        c.value("chemistry", ""), c.at("capacity_ah").get<double>(),
        c.at("r_internal").get<double>(), c.at("u_full").get<double>(),
        c.at("u_empty").get<double>(), c.at("i_max").get<double>(),
        c.value("r_thermal", 0.1), c.value("soc", 1.0), c.value("mass_kg", 0.050));

    const json& p = s.at("pack");
    v->pack = std::make_unique<Pack>(*v->cell, whole_number(p, "n_series", 1),
                                     whole_number(p, "n_parallel", 1), p.value("r_wiring", 0.0));

    const json& m = s.at("motor");
    v->motor = std::make_unique<Motor>(
        m.at("name").get<std::string>(), m.at("k_e").get<double>(), m.at("R_phase").get<double>(),
        m.at("i_no_load").get<double>(), whole_number(m, "pole_pairs", 1),
        m.at("i_max").get<double>(), m.at("v_max").get<double>(), m.value("r_thermal", 0.5));

    const json& i = s.at("inverter");
    v->inverter = std::make_unique<Inverter>(
        i.at("name").get<std::string>(), i.at("i_max").get<double>(), i.at("u_max").get<double>(),
        i.value("r_ds_on", 0.010), whole_number(i, "n_conducting", 2), i.value("f_sw", 10000.0),
        i.value("e_sw", 1.0e-4), i.value("u_sw_ref", 48.0), i.value("i_sw_ref", 40.0));

    if (s.contains("propeller")) {
        const json& q = s.at("propeller");
        v->propeller = std::make_unique<Propeller>(
            q.at("name").get<std::string>(), q.at("diameter_in").get<double>(),
            q.at("pitch_in").get<double>(), q.at("c_t").get<double>(), q.at("c_q").get<double>(),
            q.value("tip_speed_max", 240.0));
    }
    if (s.contains("propeller_table")) {
        const json& q = s.at("propeller_table");
        v->propeller_table = std::make_unique<PropellerTable>(
            q.at("name").get<std::string>(), q.at("diameter_in").get<double>(),
            q.at("pitch_in").get<double>(), q.at("static_file").get<std::string>(),
            q.at("tunnel_files").get<std::vector<std::string>>(), q.value("tip_speed_max", 240.0),
            q.value("ct_scale", 1.0), q.value("cp_scale", 1.0), q.value("data_dir", ""));
    }
    if (s.contains("airframe")) v->airframe = airframe_from_json(s.at("airframe"));
    return v;
}

std::string pack_description(const json& s) {
    return py_number(s.at("pack").at("n_series")) + "S" + py_number(s.at("pack").at("n_parallel")) +
           "P " + s.at("cell").at("chemistry").get<std::string>() + " " +
           py_number(s.at("cell").at("capacity_ah")) + " Ah cells";
}

std::string spec_title(const json& s) {
    return s.contains("_meta") ? s.at("_meta").at("title").get<std::string>() : std::string();
}

MissionRun run_mission(const json& mission_data) {
    auto v = build_vehicle(mission_data);
    if (!v->propeller) throw std::invalid_argument("run_mission: spec has no propeller block");
    Powertrain pt(*v->pack, *v->inverter, *v->motor, v->propeller.get());

    const json& info = mission_data.at("mission");
    MissionRun out;
    out.name = info.value("name", std::string("Demo"));
    out.dt = info.value("dt", 1.0);

    Simulator sim(pt, phases_from_json(info.at("phases")), out.dt);
    out.summary = sim.run();
    out.log = std::move(sim.log);
    return out;
}

MissionRun run_mission_file(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    return run_mission(json::parse(in));
}

}  // namespace aether

#include "aether/propeller_table.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "aether/data.hpp"
#include "aether/numeric.hpp"
#include "aether/propeller.hpp"

namespace aether {

namespace {

double parse_double(const std::string& s, const std::filesystem::path& path) {
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0')
        throw std::runtime_error("bad number '" + s + "' in " + path.string());
    return v;
}

// header line skipped, then every line with at least three columns gives (first three floats)
std::vector<CurvePoint> read_table(const std::filesystem::path& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path.string());
    std::vector<CurvePoint> rows;
    std::string line;
    bool first = true;
    while (std::getline(in, line)) {
        if (first) { first = false; continue; }
        std::istringstream ss(line);
        std::vector<std::string> parts;
        std::string tok;
        while (ss >> tok) parts.push_back(tok);
        if (parts.size() >= 3)
            rows.push_back({parse_double(parts[0], path), parse_double(parts[1], path),
                            parse_double(parts[2], path)});
    }
    return rows;
}

// the trailing number of "apcsf_10x7_kt0828_3008.txt" -> 3008
double rpm_of(const std::filesystem::path& p) {
    const std::string stem = p.stem().string();
    const auto us = stem.rfind('_');
    return parse_double(us == std::string::npos ? stem : stem.substr(us + 1), p);
}

}  // namespace

std::vector<CurvePoint> build_curve(const std::filesystem::path& static_file,
                                    const std::vector<std::filesystem::path>& tunnel_files) {
    const auto stat = read_table(static_file);
    if (stat.empty()) throw std::runtime_error("empty static table " + static_file.string());
    // static file columns are RPM, CT, CP: max() on the tuples picks the highest rpm row
    const CurvePoint best = *std::max_element(stat.begin(), stat.end(),
        [](const CurvePoint& a, const CurvePoint& b) {
            return std::tie(a.j, a.ct, a.cp) < std::tie(b.j, b.ct, b.cp);
        });
    std::vector<CurvePoint> curve{{0.0, best.ct, best.cp}};

    // highest-rpm tunnel file first; equal rpm keep their given order (stable, like sorted())
    std::vector<std::filesystem::path> files = tunnel_files;
    std::stable_sort(files.begin(), files.end(),
                     [](const auto& a, const auto& b) { return rpm_of(a) > rpm_of(b); });
    for (const auto& f : files) {
        const double reach = curve.back().j;
        for (const auto& r : read_table(f))
            if (r.j > reach + 1e-9) curve.push_back(r);
    }
    return curve;
}

PropellerTable::PropellerTable(std::string name_, double diameter_in_, double pitch_in_,
                               const std::string& static_file,
                               const std::vector<std::string>& tunnel_files,
                               double tip_speed_max_, double ct_scale_, double cp_scale_,
                               const std::string& data_dir_override)
    : name(std::move(name_)), diameter_in(diameter_in_), pitch_in(pitch_in_),
      diameter(diameter_in_ * INCH_TO_M), j_max(0.0), tip_speed_max(tip_speed_max_),
      ct_scale(ct_scale_), cp_scale(cp_scale_) {
    const std::filesystem::path d = data_dir_override.empty()
        ? data_dir() / "props" / "uiuc" : std::filesystem::path(data_dir_override);
    std::vector<std::filesystem::path> tunnel;
    for (const auto& f : tunnel_files) tunnel.push_back(d / f);
    curve = build_curve(d / static_file, tunnel);
    j_max = curve.back().j;
}

std::pair<double, double> PropellerTable::coefficients(double j) const {
    const auto& c = curve;
    if (j <= 0.0) return {c[0].ct * ct_scale, c[0].cp * cp_scale};
    // first index k >= 1 with J_k >= j, else the last one
    std::size_t k = c.size() - 1;
    for (std::size_t i = 1; i < c.size(); ++i)
        if (c[i].j >= j) { k = i; break; }
    const CurvePoint& a = c[k - 1];
    const CurvePoint& b = c[k];
    const double f = (j - a.j) / (b.j - a.j);
    return {(a.ct + f * (b.ct - a.ct)) * ct_scale, (a.cp + f * (b.cp - a.cp)) * cp_scale};
}

double PropellerTable::advance_ratio(double rpm) const {
    const double n = rpm / 60.0;
    return n > 0 ? v_air / (n * diameter) : std::numeric_limits<double>::infinity();
}

double PropellerTable::thrust(double rpm, double rho) const {
    const double n = rpm / 60.0;
    if (!(n > 0)) return 0.0;
    return coefficients(advance_ratio(rpm)).first * rho * n * n * std::pow(diameter, 4.0);
}

double PropellerTable::torque(double rpm, double rho) const {
    const double n = rpm / 60.0;
    if (n <= 0) return 0.0;
    return coefficients(advance_ratio(rpm)).second / (2 * PI) * rho * n * n * std::pow(diameter, 5.0);
}

double PropellerTable::power(double rpm, double rho) const {
    return 2.0 * PI * rpm / 60.0 * torque(rpm, rho);
}

double PropellerTable::tip_speed(double rpm) const {
    return std::hypot(PI * diameter * rpm / 60.0, v_air);
}

bool PropellerTable::over_tip_speed(double rpm) const { return tip_speed(rpm) > tip_speed_max; }

double PropellerTable::efficiency(double rpm, double rho) const {
    const double p = power(rpm, rho);
    return p > 0 ? thrust(rpm, rho) * v_air / p : 0.0;
}

LoadPoint PropellerTable::operating_point(double rpm, double rho) const {
    const double j = advance_ratio(rpm);
    LoadPoint p;
    p.rpm = rpm;
    p.rho = rho;
    p.thrust = thrust(rpm, rho);
    p.torque = torque(rpm, rho);
    p.power = power(rpm, rho);
    p.tip_speed = tip_speed(rpm);
    p.figure_of_merit = efficiency(rpm, rho);
    p.over_tip_speed = over_tip_speed(rpm);
    p.has_forward_flight = true;
    p.advance_ratio = j;
    p.j_in_data = j <= j_max;
    p.eta_prop = efficiency(rpm, rho);
    return p;
}

}  // namespace aether

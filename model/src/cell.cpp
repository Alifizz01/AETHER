#include "aether/cell.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <utility>

#include <nlohmann/json.hpp>

#include "aether/data.hpp"
#include "aether/numeric.hpp"

namespace aether {

Cell_simple::Cell_simple(std::string chemistry_, double capacity_ah_, double r_internal_,
                         double u_full_, double u_empty_, double i_max_, double r_thermal_,
                         double soc_, double mass_kg_)
    : chemistry(std::move(chemistry_)), capacity_ah(capacity_ah_), r_internal(r_internal_),
      u_full(u_full_), u_empty(u_empty_), i_max(i_max_), mass_kg(mass_kg_),
      r_thermal(r_thermal_), soc(soc_) {}

double Cell_simple::u_ocv() const { return u_empty + soc * (u_full - u_empty); }

double Cell_simple::terminal_voltage(double i_load) const { return u_ocv() - i_load * r_internal; }

double Cell_simple::p_loss(double i_load) const { return std::pow(i_load, 2.0) * r_internal; }

double Cell_simple::temperature(double i_load, double ambient_c) const {
    return ambient_c + p_loss(i_load) * r_thermal;
}

bool Cell_simple::over_current(double i_load) const { return std::fabs(i_load) > i_max; }

double Cell_simple::discharge(double i_load, double dt) {
    soc -= (i_load * dt) / (capacity_ah * 3600.0);
    soc = std::min(1.0, std::max(0.0, soc));
    return soc;
}

bool Cell_simple::is_empty() const { return soc <= 0.0; }

// ------------------------------------------------------------------ Cell_advanced
namespace {
void validate_table(const std::vector<double>& soc_points, const std::vector<double>& ocv_points) {
    if (soc_points.size() != ocv_points.size())
        throw std::invalid_argument("soc_points and ocv_points must be the same length");
    if (soc_points.size() < 2) throw std::invalid_argument("need at least two table points");
    if (!strictly_increasing(soc_points))
        throw std::invalid_argument("soc_points must be strictly increasing (interp needs it)");
    if (soc_points.front() < 0.0 || soc_points.back() > 1.0)
        throw std::invalid_argument("soc_points must lie in 0..1, not percent");
}

// validates, then returns the last (full) or first (empty) OCV point
double table_end(const std::vector<double>& soc_points, const std::vector<double>& ocv_points,
                 bool last) {
    validate_table(soc_points, ocv_points);
    return last ? ocv_points.back() : ocv_points.front();
}
}  // namespace

Cell_advanced::Cell_advanced(std::string chemistry_, double capacity_ah_, double r_internal_,
                             std::vector<double> soc_points_, std::vector<double> ocv_points_,
                             double i_max_, double r_thermal_, double soc_, double mass_kg_)
    // the ends of the table ARE the full and empty voltages
    : Cell_simple(std::move(chemistry_), capacity_ah_, r_internal_,
                  table_end(soc_points_, ocv_points_, true),
                  table_end(soc_points_, ocv_points_, false), i_max_, r_thermal_, soc_, mass_kg_),
      soc_points(std::move(soc_points_)), ocv_points(std::move(ocv_points_)) {}

double Cell_advanced::u_ocv() const { return interp(soc, soc_points, ocv_points); }

// ------------------------------------------------------------------ OCV data file
OcvTable load_ocv_table(const std::string& chemistry) {
    const auto path = data_dir() / "ocv_tables.json";
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path.string());
    nlohmann::json j = nlohmann::json::parse(in);
    const auto& chems = j.at("chemistries");
    if (!chems.contains(chemistry))
        throw std::runtime_error("no chemistry '" + chemistry + "' in " + path.string());
    OcvTable t;
    t.soc_points = j.at("soc_points").get<std::vector<double>>();
    t.ocv_points = chems.at(chemistry).at("ocv").get<std::vector<double>>();
    return t;
}

}  // namespace aether

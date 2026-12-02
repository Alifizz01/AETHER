#include "paramtable.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace paramtable {
namespace {
struct Row {
    const char *block, *key, *label, *unit;
    double min, max;
    int decimals;
};

// Spec units are the units of the JSON files (ohm, Hz, J), not display units.
const Row kRows[] = {
    {"motor", "k_e", "Back-EMF constant k_e", "V s/rad", 0.0005, 1, 5},
    {"motor", "R_phase", "Phase resistance", "ohm", 0.001, 5, 4},
    {"motor", "i_no_load", "No-load current", "A", 0, 50, 2},
    {"motor", "pole_pairs", "Pole pairs", "", 1, 40, 0},
    {"motor", "i_max", "Current limit", "A", 1, 300, 1},
    {"motor", "v_max", "Voltage limit", "V", 1, 100, 1},
    {"motor", "r_thermal", "Thermal resistance", "degC/W", 0.01, 20, 2},
    {"inverter", "i_max", "Phase current limit", "A", 1, 300, 1},
    {"inverter", "u_max", "Bus voltage rating", "V", 1, 100, 1},
    {"inverter", "r_ds_on", "R_DS(on), one device", "ohm", 0.0001, 0.1, 4},
    {"inverter", "n_conducting", "Devices conducting", "", 1, 3, 0},
    {"inverter", "f_sw", "Switching frequency", "Hz", 1000, 200000, 0},
    {"inverter", "e_sw", "Switching energy", "J", 0, 0.01, 6},
    {"inverter", "u_sw_ref", "e_sw ref. voltage", "V", 1, 100, 1},
    {"inverter", "i_sw_ref", "e_sw ref. current", "A", 1, 300, 1},
    {"cell", "capacity_ah", "Capacity", "Ah", 0.1, 100, 2},
    {"cell", "r_internal", "Internal resistance", "ohm", 0.0001, 1, 4},
    {"cell", "u_full", "Voltage at full", "V", 3, 5, 2},
    {"cell", "u_empty", "Voltage at empty", "V", 2, 4, 2},
    {"cell", "i_max", "Discharge limit", "A", 0.5, 300, 1},
    {"cell", "r_thermal", "Thermal resistance", "degC/W", 0.01, 20, 2},
    {"cell", "mass_kg", "Cell mass", "kg", 0.005, 1, 3},
    {"pack", "n_series", "Cells in series", "", 1, 24, 0},
    {"pack", "n_parallel", "Cells in parallel", "", 1, 16, 0},
    {"pack", "r_wiring", "Wiring resistance", "ohm", 0, 0.5, 4},
    {"propeller", "diameter_in", "Diameter", "in", 1, 60, 1},
    {"propeller", "pitch_in", "Pitch", "in", 1, 40, 1},
    {"propeller", "c_t", "Thrust coefficient c_t", "", 0.001, 1, 4},
    {"propeller", "c_q", "Torque coefficient c_q", "", 0.0001, 1, 4},
    {"propeller", "tip_speed_max", "Tip speed limit", "m/s", 10, 500, 0},
    {"propeller_table", "diameter_in", "Diameter", "in", 1, 60, 1},
    {"propeller_table", "pitch_in", "Pitch", "in", 1, 40, 1},
    {"propeller_table", "tip_speed_max", "Tip speed limit", "m/s", 10, 500, 0},
    {"airframe", "span_m", "Wing span", "m", 0.1, 10, 2},
    {"airframe", "wing_area_m2", "Wing area", "m2", 0.01, 5, 3},
    {"airframe", "cd0", "Zero-lift drag cd0", "", 0.001, 0.5, 4},
    {"airframe", "cd0_lift_system", "cd0, lift system", "", 0, 0.5, 4},
    {"airframe", "oswald_e", "Oswald efficiency e", "", 0.3, 1, 2},
    {"airframe", "cl_max", "Max lift coeff.", "", 0.3, 3, 2},
    {"airframe", "alpha_l0_deg", "Zero-lift angle", "deg", -10, 5, 1},
    {"airframe", "dry_mass_kg", "Dry mass", "kg", 0.05, 50, 3},
};

const Row* find(const QString& block, const QString& key)
{
    for (const Row& r : kRows)
        if (block == r.block && key == r.key) return &r;
    return nullptr;
}
}  // namespace

bool lookup(const QString& block, const QString& key, Param& out)
{
    const Row* r = find(block, key);
    if (!r) return false;
    out = Param{r->key, r->label, r->unit, block, 0, r->min, r->max, r->decimals, false};
    return true;
}

QVector<Param> specParams(const nlohmann::json& spec, const QString& block, const QString& group)
{
    QVector<Param> out;
    const std::string b = block.toStdString();
    if (!spec.contains(b) || !spec.at(b).is_object()) return out;
    for (auto it = spec.at(b).begin(); it != spec.at(b).end(); ++it) {
        if (!it.value().is_number()) continue;
        const QString key = QString::fromStdString(it.key());
        Param p;
        p.key = "spec|" + block + "|" + key;
        p.group = group;
        p.value = it.value().get<double>();
        if (const Row* r = find(block, key)) {
            p.label = r->label;
            p.unit = r->unit;
            p.min = r->min;
            p.max = r->max;
            p.decimals = r->decimals;
        } else {
            p.label = key;  // not in the table: raw name, no unit
            p.min = -1e9;
            p.max = 1e9;
            p.decimals = 4;
        }
        // a value outside the table limits must stay visible and editable
        p.min = std::min(p.min, p.value);
        p.max = std::max(p.max, p.value);
        out.push_back(p);
    }
    return out;
}

bool splitSpecKey(const QString& k, QString& block, QString& key)
{
    const QStringList parts = k.split('|');
    if (parts.size() != 3 || parts[0] != "spec") return false;
    block = parts[1];
    key = parts[2];
    return true;
}

void applyToSpec(nlohmann::json& spec, const QString& block, const QString& key, double value)
{
    const std::string b = block.toStdString(), k = key.toStdString();
    if (!spec.contains(b) || !spec.at(b).contains(k)) throw std::out_of_range("no spec key " + b + "." + k);
    const Row* r = find(block, key);
    const bool whole = (r && r->decimals == 0 && r->max < 1e4) || spec.at(b).at(k).is_number_integer();
    if (whole && std::floor(value) == value)
        spec[b][k] = static_cast<long long>(value);
    else
        spec[b][k] = value;
}

}  // namespace paramtable

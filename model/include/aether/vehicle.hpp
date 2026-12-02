// Builds the model objects from a vehicle spec JSON (aether/missions/*.json).
// Not a Python module: the Python simulators each repeat this in their _build(); here it is
// done once, so the simulators and the UI do not have to.
//
// Spec blocks read: motor, inverter, cell, pack, and when present propeller, propeller_table,
// airframe (and vehicle_type from _meta). Keys that are missing take the Python constructor
// defaults. Mission phases are not read (that belongs to the simulator, not to the model).
#pragma once

#include <memory>
#include <optional>
#include <string>

#include "aether/cell.hpp"
#include "aether/inverter.hpp"
#include "aether/motor.hpp"
#include "aether/pack.hpp"
#include "aether/propeller.hpp"
#include "aether/propeller_table.hpp"

namespace aether {

// the "airframe" block of the fixed-wing and VTOL specs, as plain numbers
struct Airframe {
    double span_m = 0.0;
    double wing_area_m2 = 0.0;
    double cd0 = 0.0;
    double cd0_lift_system = 0.0;    // VTOL only, 0 when absent
    double oswald_e = 0.0;
    double cl_max = 0.0;
    double alpha_l0_deg = 0.0;
    double dry_mass_kg = 0.0;
};

// Owns everything; the pack points at the cell inside it, so keep it behind the unique_ptr.
struct Vehicle {
    std::string vehicle_type;                          // "" if the spec has no _meta
    std::unique_ptr<Cell_simple> cell;
    std::unique_ptr<Pack> pack;
    std::unique_ptr<Motor> motor;
    std::unique_ptr<Inverter> inverter;
    std::unique_ptr<Propeller> propeller;              // null if the spec has none
    std::unique_ptr<PropellerTable> propeller_table;   // null if the spec has none
    std::optional<Airframe> airframe;
};

// Throws std::runtime_error (file cannot be opened), nlohmann::json exceptions (bad or missing
// keys) or std::invalid_argument (non-integer n_series / n_parallel, or the model's own checks).
std::unique_ptr<Vehicle> load_vehicle(const std::string& spec_path);

}  // namespace aether

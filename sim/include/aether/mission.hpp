// Helpers that every simulator in this layer shares: build the model objects from a parsed
// vehicle spec, describe the vehicle for a UI, and run the demo mission.
//
// build_vehicle() does what aether::load_vehicle() does, but from a nlohmann::json that is
// already parsed (load_vehicle only takes a file path, and the sim classes take the spec the
// way Python does, as a dict).
// run_mission() is the compute part of aether/analysis/mission_demo.py (run_mission): no
// matplotlib, no printing, no result files.
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/simulator.hpp"
#include "aether/vehicle.hpp"

namespace aether {

// printf into a std::string (for the Python f-string reasons, e.g. "%.2f")
std::string strf(const char* fmt, ...);

// Same as load_vehicle(path) for a spec that is already parsed. Missing optional blocks leave
// the pointer null. Throws nlohmann::json exceptions for missing keys, std::invalid_argument
// for the model's own checks.
std::unique_ptr<Vehicle> build_vehicle(const nlohmann::json& spec);

// the "airframe" block of a spec as plain numbers
Airframe airframe_from_json(const nlohmann::json& airframe_block);

// "6S2P NMC 3.0 Ah cells": the pack line of the old studio, numbers printed like Python prints
// them (3.0 stays "3.0", an integer in the JSON stays an integer).
std::string pack_description(const nlohmann::json& spec);

// _meta.title, or "" when the spec has no _meta (mission_demo.json has none)
std::string spec_title(const nlohmann::json& spec);

// What the old studio server showed in its "vehicle" block. One struct for the three vehicles;
// a field a vehicle does not have is 0 / "" / nullopt. Filled by vehicle_summary() of
// LiveFlight, LiveCruise and LiveVTOL.
struct VehicleSummary {
    std::string title;              // _meta.title, "" if none
    std::string pack;               // pack_description(), e.g. "6S2P NMC 3.0 Ah cells"
    double pack_mass_kg = 0.0;      // kg, with the default packaging factor 1.10
    double energy_wh = 0.0;         // Wh, open-circuit energy of the full pack
    std::string motor;              // motor name
    std::string propeller;          // multirotor: propeller name; fixed wing: propeller_table name; VTOL: the lift propeller
    std::string cruise_propeller;   // VTOL only: propeller_table name, "" otherwise
    double tip_speed_max = 0.0;     // m/s. VTOL: lift propeller, fixed wing: table propeller
    double j_max = 0.0;             // advance ratio limit of the measured table (fixed wing and VTOL cruise prop), else 0
    int rotors = 0;                 // lift rotors: n for the multirotor, 4 for the VTOL, 0 for the fixed wing
    std::optional<Airframe> airframe;   // fixed wing and VTOL
};

// ------------------------------------------------------------------ the demo mission
// What run_mission() returns: the summary and the whole time series (one StepRecord per step,
// the same rows Simulator.log holds in Python).
struct MissionRun {
    std::string name;               // mission.name, "Demo" if absent
    double dt = 1.0;                // s, mission.dt (1.0 if absent)
    MissionSummary summary;
    std::vector<StepRecord> log;
};

// Port of mission_demo.run_mission(): builds the powertrain from the spec's motor, inverter,
// cell, pack and propeller blocks, flies spec["mission"]["phases"] and summarises.
MissionRun run_mission(const nlohmann::json& mission_data);
// Same, reading the JSON file first (e.g. <missions dir>/mission_demo.json).
MissionRun run_mission_file(const std::string& path);

}  // namespace aether

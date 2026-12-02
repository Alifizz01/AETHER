// Time-stepping mission simulator. Port of aether/sim/simulator.py.
//
// Advances a Powertrain through a phased mission over time:
//   1. Demand: query what thrust is demanded at time t from the mission phases
//   2. Solve: ask the Powertrain what duty and operating point satisfy that demand
//   3. State: discharge the pack by i_dc for dt seconds
//   4. Stop check: empty pack, thrust unreachable, mission end
//   5. Log: record the full state at each step
//
// Python's None for "no reason yet" is the empty string here (stopped_because, stop_reason()).
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/pack.hpp"
#include "aether/powertrain.hpp"

namespace aether {

// One mission phase. Python reads duration_s or duration, thrust_n or thrust, "unnamed" and 0.0
// as defaults; phases_from_json() does the same.
struct MissionPhase {
    std::string name = "unnamed";
    double duration_s = 0.0;   // s
    double thrust_n = 0.0;     // N demanded from the (single) rotor
};

// the mission list of a spec: spec["mission"]["phases"]
std::vector<MissionPhase> phases_from_json(const nlohmann::json& phases);

// One row of Simulator.log: t, phase, thrust_demand, soc, then every key of the Powertrain
// point (Point: duty, rpm, u_dc, i_dc, p_pack_in, eta_total, thrust, ...), flat like the dict.
struct StepRecord : Point {
    double t = 0.0;               // s, start of the step
    std::string phase;
    double thrust_demand = 0.0;   // N
    double soc = 0.0;             // 0..1, before the step discharges the pack
};

// Simulator.summarise(). With an empty log only stopped_because (or "NO_DATA") and soc_at_end
// are non-zero.
struct MissionSummary {
    double endurance_s = 0.0;       // s, start time of the last step
    std::string stopped_because;    // "" = None (still running, log not empty)
    double energy_wh = 0.0;         // Wh, sum of p_pack_in * dt
    double min_cell_v = 0.0;        // V, lowest u_dc over the run divided by the series count
    double soc_at_end = 0.0;        // 0..1
    double duty_at_end = 0.0;       // 0..1
    double mean_eta = 0.0;          // mean of eta_total over the steps
    int steps = 0;
};

struct Simulator {
    Powertrain& powertrain;
    std::vector<MissionPhase> mission;
    double dt;                      // s
    double rho;                     // kg/m^3

    double t = 0.0;                 // s
    std::vector<StepRecord> log;
    std::string stopped_because;    // "" = None. Else PACK_EMPTY, MISSION_COMPLETED, THRUST_UNREACHABLE, TIME_LIMIT

    // The powertrain's pack must be a Pack (summarise() needs its series count). Throws
    // std::invalid_argument otherwise.
    Simulator(Powertrain& powertrain, std::vector<MissionPhase> mission, double dt = 1.0,
              double rho = RHO_SEA_LEVEL);

    // Reset clock and log. Like Python, the pack is NOT reset: the caller does that.
    void reset();

    // The phase that t falls into, or nullptr when the mission is finished (Python: (None, None)).
    const MissionPhase* demand(double t) const;

    // "" while the simulation should go on, else the reason (PACK_EMPTY, MISSION_COMPLETED, or an earlier stop)
    std::string stop_reason() const;

    // One dt step. Returns the new row (it lives in `log`, valid until the next step), or nullptr
    // when stopped (Python: None).
    const StepRecord* step();

    // Step until stopped, or until t >= max_time (then stopped_because = TIME_LIMIT).
    MissionSummary run(std::optional<double> max_time = std::nullopt);

    MissionSummary summarise() const;

private:
    Pack* pack_;
};

}  // namespace aether

#include "aether/simulator.hpp"

#include <algorithm>
#include <stdexcept>

namespace aether {

std::vector<MissionPhase> phases_from_json(const nlohmann::json& phases) {
    std::vector<MissionPhase> out;
    for (const auto& p : phases) {
        MissionPhase m;
        // Python: phase.get("duration_s", phase.get("duration", 0.0)), same for thrust
        m.duration_s = p.value("duration_s", p.value("duration", 0.0));
        m.thrust_n = p.value("thrust_n", p.value("thrust", 0.0));
        m.name = p.value("name", std::string("unnamed"));
        out.push_back(std::move(m));
    }
    return out;
}

Simulator::Simulator(Powertrain& powertrain, std::vector<MissionPhase> mission, double dt, double rho)
    : powertrain(powertrain), mission(std::move(mission)), dt(dt), rho(rho),
      pack_(dynamic_cast<Pack*>(powertrain.pack)) {
    if (!pack_) throw std::invalid_argument("Simulator needs a Pack on the powertrain");
}

void Simulator::reset() {
    t = 0.0;
    log.clear();
    stopped_because.clear();
}

const MissionPhase* Simulator::demand(double time) const {
    double remaining = time;
    for (const MissionPhase& phase : mission) {
        if (remaining < phase.duration_s) return &phase;
        remaining -= phase.duration_s;
    }
    return nullptr;
}

std::string Simulator::stop_reason() const {
    if (!stopped_because.empty()) return stopped_because;
    if (pack_->is_empty()) return "PACK_EMPTY";
    if (!demand(t)) return "MISSION_COMPLETED";
    return "";
}

const StepRecord* Simulator::step() {
    if (!stopped_because.empty()) return nullptr;

    const MissionPhase* phase = demand(t);
    if (!phase) {
        stopped_because = "MISSION_COMPLETED";
        return nullptr;
    }
    const double t_step = t;

    Point point;
    try {
        const double duty = powertrain.duty_for_thrust(phase->thrust_n, rho);
        point = powertrain.solve_loaded(duty, rho);
    } catch (const ThrustUnreachable&) {
        stopped_because = "THRUST_UNREACHABLE";
        return nullptr;
    }

    // snapshot at instant t, before discharging
    StepRecord rec;
    static_cast<Point&>(rec) = point;
    rec.t = t_step;
    rec.phase = phase->name;
    rec.thrust_demand = phase->thrust_n;
    rec.soc = pack_->soc();
    log.push_back(std::move(rec));

    pack_->discharge(point.i_dc, dt);
    t += dt;

    if (pack_->is_empty()) stopped_because = "PACK_EMPTY";
    return &log.back();
}

MissionSummary Simulator::run(std::optional<double> max_time) {
    while (true) {
        if (max_time && t >= *max_time) {
            if (stopped_because.empty()) stopped_because = "TIME_LIMIT";
            break;
        }
        if (!step()) break;
    }
    return summarise();
}

MissionSummary Simulator::summarise() const {
    MissionSummary s;
    if (log.empty()) {
        s.stopped_because = stopped_because.empty() ? "NO_DATA" : stopped_because;
        s.soc_at_end = pack_->soc();
        return s;
    }
    // simplification: Python sums with sum() / statistics.fmean (exactly rounded sums). Here a
    // long double running sum, which differs from those by at most the last bit of a double.
    long double e = 0.0L, eta = 0.0L;
    double min_u = log.front().u_dc;
    for (const StepRecord& r : log) {
        e += r.p_pack_in;
        eta += r.eta_total;
        min_u = std::min(min_u, r.u_dc);
    }
    s.endurance_s = log.back().t;
    s.stopped_because = stopped_because;
    s.energy_wh = static_cast<double>(e) * dt / 3600.0;
    s.min_cell_v = min_u / pack_->series;
    s.soc_at_end = pack_->soc();
    s.duty_at_end = log.back().duty;
    s.mean_eta = static_cast<double>(eta / static_cast<long double>(log.size()));
    s.steps = static_cast<int>(log.size());
    return s;
}

}  // namespace aether

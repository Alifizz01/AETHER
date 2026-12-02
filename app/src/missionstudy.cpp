// The mission study: run_mission of the sim layer on the loaded multirotor spec.
#include "studies.hpp"

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "aether/mission.hpp"

#include <cmath>
#include <exception>

namespace studies {
StudyResult mission(const nlohmann::json& spec)
{
    if (!spec.contains("mission") || !spec.at("mission").contains("phases"))
        return failedStudy(kMission, "the loaded spec has no \"mission\" block with phases (only the multirotor demo spec has one)");
    try {
        const aether::MissionRun run = aether::run_mission(spec);
        if (run.log.empty()) return failedStudy(kMission, "the mission produced no steps");

        StudyResult r;
        r.name = kMission;
        r.followsVehicle = true;
        r.note = QString("Loaded vehicle spec, mission \"%1\", step %2 s. One powertrain (one rotor, one pack) flies the phases.")
                     .arg(QString::fromStdString(run.name)).arg(run.dt, 0, 'g', 3);
        QVector<double> t, thrust, duty, cur, volt, soc;
        QVector<QPair<double, QString>> bounds;
        std::string phase;
        for (const aether::StepRecord& s : run.log) {
            t.push_back(s.t);
            thrust.push_back(s.thrust_demand);
            duty.push_back(s.duty);
            cur.push_back(s.i_dc);
            volt.push_back(s.u_dc);
            soc.push_back(s.soc * 100.0);
            if (s.phase != phase) {
                if (!phase.empty()) bounds.push_back({s.t, QString::fromStdString(s.phase)});
                phase = s.phase;
            }
        }
        const double t1 = run.log.back().t + run.dt;  // the last step covers dt more
        auto add = [&](const QString& title, const QString& name, const QVector<double>& y, bool labels) {
            StudyPlot p;
            p.title = title;
            p.xTitle = "Time (s)";
            p.xLo = 0;
            p.xHi = t1;
            StudySeries s;
            s.name = name;
            s.x = t;
            s.y = y;
            p.series.push_back(s);
            for (const auto& b : bounds) p.vlines.push_back({b.first, labels ? b.second : QString()});
            r.plots.push_back(p);
        };
        add("Thrust demand (N)", "thrust_demand", thrust, true);
        add("Duty (-)", "duty", duty, false);
        add("Pack current (A)", "i_dc", cur, false);
        add("Bus voltage (V)", "u_dc", volt, false);
        add("State of charge (%)", "soc", soc, false);

        const auto& sm = run.summary;
        r.readout.header = {"Quantity", "Value", "Quantity", "Value"};
        r.readout.rows = {
            {"Endurance (start of last step)", num(sm.endurance_s, 0, "s"), "Lowest cell voltage", num(sm.min_cell_v, 2, "V")},
            {"Stopped because", sm.stopped_because.empty() ? "--" : QString::fromStdString(sm.stopped_because), "State of charge at the end", num(sm.soc_at_end * 100, 1, "%")},
            {"Energy from the pack", num(sm.energy_wh, 2, "Wh"), "Duty at the end", num(sm.duty_at_end, 3)},
            {"Steps", QString::number(sm.steps), "Mean pack to shaft efficiency", num(sm.mean_eta * 100, 1, "%")},
        };
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kMission, e.what());
    }
}
}  // namespace studies

// The four studies that run the figure functions of the analysis layer as they are (fixed demo rigs).
#include "studies.hpp"

#include "aether/figures.hpp"

#include <cmath>
#include <exception>

namespace studies {
QVector<double> toQ(const std::vector<double>& v) { return QVector<double>(v.begin(), v.end()); }

QVector<double> scaled(const std::vector<double>& v, double factor)
{
    QVector<double> out;
    out.reserve(static_cast<int>(v.size()));
    for (double d : v) out.push_back(d * factor);
    return out;
}

namespace {
StudySeries line(const QString& name, const std::vector<double>& x, const std::vector<double>& y, SeriesStyle st = SeriesStyle::Line)
{
    StudySeries s;
    s.name = name;
    s.x = toQ(x);
    s.y = toQ(y);
    s.style = st;
    return s;
}
const char* const kDemoRig = "Demo rig of the figure script: 6S2P LiPo, ESC 60 A, 900 Kv motor, 10x4.5 propeller (not the loaded vehicle).";
}  // namespace

StudyResult operatingPoint()
{
    try {
        const aether::OperatingPointFigure f = aether::operating_point_figure();
        StudyResult r;
        r.name = kOperatingPoint;
        r.note = kDemoRig;
        StudyPlot p;
        p.title = "Motor torque against propeller load torque (Nm)";
        p.xTitle = "Shaft speed (rpm)";
        p.xLo = 0;
        p.xHi = f.x_max;
        p.yLo = -0.05;
        p.yHi = f.y_max;
        p.series.push_back(line("prop_torque", f.rpm, f.prop_torque));
        StudySeries settle;
        settle.name = "settle";
        settle.style = SeriesStyle::Markers;
        for (const aether::MotorLine& m : f.motor_lines) {
            p.series.push_back(line(QString("duty %1").arg(m.duty, 0, 'f', 1), m.rpm, m.torque));
            settle.x.push_back(m.settle_rpm);
            settle.y.push_back(m.settle_torque_nm);
        }
        p.series.push_back(settle);
        r.plots.push_back(p);
        r.readout.header = {"Duty", "Settles at (rpm)", "Torque (Nm)", "Thrust (N)"};
        for (const aether::MotorLine& m : f.motor_lines)
            r.readout.rows.push_back({num(m.duty, 2), num(m.settle_rpm, 0), num(m.settle_torque_nm, 3), num(m.settle_thrust_n, 2)});
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kOperatingPoint, e.what());
    }
}

StudyResult chainSweep()
{
    try {
        const aether::ChainSweepFigure f = aether::chain_sweep_figure();
        StudyResult r;
        r.name = kChainSweep;
        r.note = QString("Demo rig of the figure script: %1 (not the loaded vehicle).").arg(QString::fromStdString(f.title));
        const QString x = "Duty (-)";
        auto add = [&](const QString& title, const char* name, const std::vector<double>& y) {
            StudyPlot p;
            p.title = title;
            p.xTitle = x;
            p.xLo = 0;
            p.xHi = 1.0;
            p.series.push_back(line(name, f.duty, y));
            r.plots.push_back(p);
        };
        add("Shaft speed (rpm)", "rpm", f.rpm);
        add("Thrust (N)", "thrust_n", f.thrust_n);
        add("Pack current (A)", "i_dc_a", f.i_dc_a);
        add("Bus voltage (V)", "u_dc_v", f.u_dc_v);
        add("Pack to shaft efficiency (%)", "eta_total_pct", f.eta_total_pct);
        r.plots.back().vlines.push_back({f.peak_duty, QString::fromStdString(f.peak_label)});
        r.readout.header = {"Duty", "Speed (rpm)", "Thrust (N)", "Pack current (A)", "Bus voltage (V)", "Pack to shaft (%)", "Remark"};
        for (std::size_t i = 0; i < f.duty.size(); ++i) {
            const bool peak = i == f.peak_index;
            const int d100 = static_cast<int>(std::lround(f.duty[i] * 100));
            if (!peak && d100 % 20 != 0) continue;  // every 0.20 and the peak
            r.readout.rows.push_back({num(f.duty[i], 2), num(f.rpm[i], 0), num(f.thrust_n[i], 2), num(f.i_dc_a[i], 2),
                                      num(f.u_dc_v[i], 2), num(f.eta_total_pct[i], 1), peak ? "peak efficiency" : ""});
        }
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kChainSweep, e.what());
    }
}

StudyResult capacity()
{
    try {
        const aether::CapacityDemo d = aether::capacity_demo();
        StudyResult r;
        r.name = kCapacity;
        r.note = QString("Demo cells of the capacity script: 1.0 Ah and 3.0 Ah, same chemistry, both discharged at %1 A.").arg(d.current_a, 0, 'f', 1);
        StudyPlot t, s;
        t.title = "Terminal voltage against time (V)";
        t.xTitle = "Time (min)";
        s.title = "Terminal voltage against state of charge (V)";
        s.xTitle = "State of charge (%)";
        for (const aether::DischargeCurve* c : {&d.small_cell, &d.big_cell}) {
            const QString n = QString("%1 Ah").arg(c->capacity_ah, 0, 'f', 1);
            t.series.push_back(line(n, c->t_min, c->u_term_v));
            s.series.push_back(line(n, c->soc_pct, c->u_term_v));
        }
        r.plots = {t, s};
        r.readout.header = {"Cell", "Runtime (min)", "Capacity / current (min)"};
        for (const aether::DischargeCurve* c : {&d.small_cell, &d.big_cell})
            r.readout.rows.push_back({num(c->capacity_ah, 1, "Ah"), num(c->runtime_min, 2), num(c->capacity_ah / d.current_a * 60.0, 2)});
        r.readout.rows.push_back({"Runtime ratio big / small", num(d.runtime_ratio, 3), "3.000"});
        r.readout.rows.push_back({"Four asserts of the script", d.checks_pass ? "pass" : "FAIL", ""});
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kCapacity, e.what());
    }
}

StudyResult loadTypes()
{
    try {
        const aether::LoadTypesDemo d = aether::load_types_demo();
        StudyResult r;
        r.name = kLoadTypes;
        r.note = QString("Demo cell of the load types script: 3 Ah NMC, all three loads start at %1 A.").arg(d.i_start_a, 0, 'f', 1);
        StudyPlot i, u;
        i.title = "Cell current (A)";
        i.xTitle = "Time (min)";
        u.title = "Terminal voltage (V)";
        u.xTitle = "Time (min)";
        r.readout.header = {"Load", "Setpoint", "Runtime (min)"};
        for (const aether::LoadRun& run : d.runs) {
            const QString n = QString::fromStdString(run.mode);
            i.series.push_back(line(n, run.t_min, run.i_a));
            u.series.push_back(line(n, run.t_min, run.u_v));
            const QString unit = run.mode == "CR" ? "ohm" : run.mode == "CC" ? "A" : "W";
            r.readout.rows.push_back({QString::fromStdString(run.label), num(run.setpoint, 2, unit), num(run.runtime_min, 1)});
        }
        r.readout.rows.push_back({"Asserts of the script", d.checks_pass ? "pass" : "FAIL", ""});
        r.plots = {i, u};
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kLoadTypes, e.what());
    }
}
}  // namespace studies

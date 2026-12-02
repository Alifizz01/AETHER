// Self-test of the ANALYSIS tab: every study, the chain sweep against the README table, the mission, the report.
#include "selftest.hpp"

#include "analysiscontroller.hpp"
#include "diagnosticviewer.hpp"
#include "hardwarecontroller.hpp"
#include "mainwindow.hpp"
#include "paths.hpp"
#include "studio.hpp"
#include "studytab.hpp"

#include "aether/bench_demos.hpp"
#include "aether/emulator.hpp"
#include "aether/figures.hpp"

#include <QTabWidget>
#include <QTreeWidget>
#include <cmath>
#include <cstdio>

using selftest::check;

namespace {
StudyTab* tabNamed(Studio& st, const QString& name)
{
    QTabWidget* tabs = st.window().centreTabs();
    for (int i = 1; i < tabs->count(); ++i)
        if (tabs->tabText(i) == name) return qobject_cast<StudyTab*>(tabs->widget(i));
    return nullptr;
}

// non-empty series, finite x, no infinite y, at least two finite points (NaN is how a plot leaves a gap)
bool seriesOk(const StudyResult& r, QString* why)
{
    if (r.plots.isEmpty()) {
        *why = "no plots";
        return false;
    }
    for (const StudyPlot& p : r.plots) {
        if (p.series.isEmpty()) {
            *why = "plot without series: " + p.title;
            return false;
        }
        for (const StudySeries& s : p.series) {
            int finite = 0;
            if (s.x.isEmpty() || s.x.size() != s.y.size()) {
                *why = "empty or ragged series " + s.name;
                return false;
            }
            for (int i = 0; i < s.x.size(); ++i) {
                if (!std::isfinite(s.x[i]) || std::isinf(s.y[i])) {
                    *why = "non-finite value in " + s.name;
                    return false;
                }
                finite += std::isfinite(s.y[i]);
            }
            if (finite < 2 && s.style != SeriesStyle::Markers) {
                *why = "fewer than 2 finite points in " + s.name;
                return false;
            }
        }
    }
    return true;
}

int errorLines(Studio& st)
{
    DiagnosticViewer* dv = st.window().diagnostics();
    int n = 0;
    for (int i = 0; i < dv->topLevelItemCount(); ++i) n += dv->topLevelItem(i)->text(1) == "Error";
    return n;
}

QString cell(const StudyResult& r, int row, int col) { return r.readout.rows.value(row).value(col); }
}  // namespace

void runStudyTests(Studio& st)
{
    Session& s = st.session();
    s.selectVehicle(VehicleType::Multirotor, 4);
    st.window().diagnostics()->clear();

    const char* const names[] = {"operating-point", "chain-sweep", "motor-map", "inverter-map", "capacity", "load-types", "mission", "bench-campaign"};
    for (const char* n : names) {
        const bool ran = st.analysis()->run(n);
        StudyTab* tab = nullptr;
        for (int i = 1; i < st.window().centreTabs()->count(); ++i)
            if (auto* t = qobject_cast<StudyTab*>(st.window().centreTabs()->widget(i)))
                if (QString(n).replace('-', ' ').compare(st.window().centreTabs()->tabText(i), Qt::CaseInsensitive) == 0) tab = t;
        QString why;
        const bool ok = ran && tab && seriesOk(tab->result(), &why) && !tab->result().readout.rows.isEmpty();
        check(ok, QString("study %1: tab exists, series non-empty and finite, read-out filled").arg(n), why);
    }
    check(errorLines(st) == 0, "studies on the multirotor demo spec: no Error line in the Diagnostic Viewer");

    // chain sweep against the README table of the Python version, called directly (the study runs on the same demo rig)
    const aether::ChainSweepFigure f = aether::chain_sweep_figure();
    std::size_t k = 0;
    for (std::size_t i = 0; i < f.duty.size(); ++i)
        if (std::fabs(f.duty[i] - 0.6) < 1e-9) k = i;
    std::printf("INFO: chain sweep, C++ layer, duty %.2f: %.0f rpm, %.2f N, %.2f A, %.2f V, %.1f %%\n", f.duty[k], f.rpm[k], f.thrust_n[k], f.i_dc_a[k],
                f.u_dc_v[k], f.eta_total_pct[k]);
    std::printf("INFO: chain sweep, README (Python), duty 0.60: 11162 rpm, 17.65 N, 19.98 A, 23.90 V, 78.1 %%\n");
    check(std::lround(f.rpm[k]) == 11162 && std::fabs(f.thrust_n[k] - 17.65) < 0.005 && std::fabs(f.i_dc_a[k] - 19.98) < 0.005 &&
              std::fabs(f.u_dc_v[k] - 23.90) < 0.005 && std::fabs(f.eta_total_pct[k] - 78.1) < 0.05,
          "chain sweep duty 0.6 equals the README table of the Python version (rounded as printed there)");
    StudyTab* sweep = tabNamed(st, "Chain Sweep");
    bool row06 = false;
    if (sweep)
        for (int r = 0; r < sweep->result().readout.rows.size(); ++r)
            row06 = row06 || (cell(sweep->result(), r, 0) == "0.60" && cell(sweep->result(), r, 1) == "11162" && cell(sweep->result(), r, 2) == "17.65" &&
                              cell(sweep->result(), r, 3) == "19.98" && cell(sweep->result(), r, 4) == "23.90" && cell(sweep->result(), r, 5) == "78.1");
    check(row06, "the Chain Sweep tab shows that row: 0.60, 11162, 17.65, 19.98, 23.90, 78.1");

    // the motor map follows the loaded vehicle: doubling R_phase changes the peak efficiency in the open tab
    StudyTab* mm = tabNamed(st, "Motor Map");
    const QString before = mm ? cell(mm->result(), 0, 1) : QString();
    st.editSpec("motor", "R_phase", s.spec().at("motor").at("R_phase").get<double>() * 2);
    mm = tabNamed(st, "Motor Map");
    check(mm && cell(mm->result(), 0, 1) != before, "Motor Map tab follows the loaded vehicle: doubling R_phase changes the peak efficiency",
          before + " to " + (mm ? cell(mm->result(), 0, 1) : QString("tab gone")));
    s.selectVehicle(VehicleType::Multirotor, 4);

    // mission: phase boundaries and summary
    StudyTab* mt = tabNamed(st, "Mission");
    check(mt && mt->result().plots.size() == 5 && mt->result().plots[0].vlines.size() == 3 && !mt->result().plots[0].vlines[0].second.isEmpty(),
          "Mission tab: 5 plots, 3 labelled phase boundaries for the 4 phases of the spec");

    // bench campaign: rows = requirements for config B times the points
    const aether::Spec spec = aether::load_spec((paths::missionsDir()).toStdString() + "/spec_1.json");
    aether::VirtualBench vb;
    vb.connect();
    const aether::BenchSilResult res = aether::bench_sil_demo(vb, spec, "B");
    const std::size_t expected = aether::requirements_for(spec, "B").size() * spec.points.size();
    StudyTab* bc = tabNamed(st, "Bench Campaign");
    check(bc && !bc->result().report.isEmpty() && res.rows.size() == expected && bc->result().readout.rows.value(2).value(1).toInt() == static_cast<int>(expected),
          "bench campaign: report text non-empty, rows = requirements x points",
          QString("%1 rows = %2 requirements x %3 points").arg(res.rows.size()).arg(aether::requirements_for(spec, "B").size()).arg(spec.points.size()));
    check(st.analysis()->hasReport() && st.analysis()->lastReport().report == QString::fromStdString(res.report),
          "Open Report keeps the report text of the layer unchanged");

    // a plane has no mission block: the reason goes to the Diagnostic Viewer, no tab
    s.selectVehicle(VehicleType::Plane, 4);
    const int errBefore = errorLines(st);
    check(!st.analysis()->run("mission") && errorLines(st) == errBefore + 1 && !tabNamed(st, "Mission"),
          "Run Mission on a vehicle without a mission block: one Error line, the Mission tab closes");
    s.selectVehicle(VehicleType::Multirotor, 4);

    // shadow run on the virtual bench, direct
    check(st.hardware()->shadowOnVirtualBench() && tabNamed(st, "Shadow Run") && tabNamed(st, "Shadow Run")->result().perSignal.rows.size() == 3,
          "shadow run on the virtual bench: tab with the grade of u_bus, i_dc and rpm");
}

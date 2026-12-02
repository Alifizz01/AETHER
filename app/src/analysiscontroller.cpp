#include "analysiscontroller.hpp"

#include "diagnosticviewer.hpp"
#include "mainwindow.hpp"
#include "studies.hpp"
#include "studio.hpp"
#include "studytab.hpp"

#include <QAction>
#include <QApplication>
#include <QElapsedTimer>
#include <QTabWidget>

namespace {
struct Entry {
    const char* cli;
    const char* title;
};
const Entry kEntries[] = {{"operating-point", studies::kOperatingPoint}, {"chain-sweep", studies::kChainSweep},
                          {"motor-map", studies::kMotorMap},             {"inverter-map", studies::kInverterMap},
                          {"capacity", studies::kCapacity},              {"load-types", studies::kLoadTypes},
                          {"mission", studies::kMission},                {"bench-campaign", studies::kBenchCampaign}};
}  // namespace

QStringList AnalysisController::names()
{
    QStringList l;
    for (const Entry& e : kEntries) l << e.cli;
    return l;
}

AnalysisController::AnalysisController(Studio& studio) : QObject(&studio), studio_(studio)
{
    const MainWindow::Actions& a = studio.window().actions();
    auto bind = [this](QAction* act, const char* name) { connect(act, &QAction::triggered, this, [this, name] { run(name); }); };
    bind(a.operatingPoint, "operating-point");
    bind(a.sweep, "chain-sweep");
    bind(a.motorMap, "motor-map");
    bind(a.inverterMap, "inverter-map");
    bind(a.capacity, "capacity");
    bind(a.loadTypes, "load-types");
    bind(a.runMission, "mission");
    bind(a.validate, "bench-campaign");
    connect(a.openReport, &QAction::triggered, this, &AnalysisController::showReport);
    connect(&studio.session(), &Session::modelRebuilt, this, [this] { refreshOpen(); });
}

StudyResult AnalysisController::compute(const QString& name) const
{
    const nlohmann::json& spec = studio_.session().spec();
    if (name == "operating-point") return studies::operatingPoint();
    if (name == "chain-sweep") return studies::chainSweep();
    if (name == "motor-map") return studies::motorMap(spec);
    if (name == "inverter-map") return studies::inverterMap(spec);
    if (name == "capacity") return studies::capacity();
    if (name == "load-types") return studies::loadTypes();
    if (name == "bench-campaign") return studies::benchCampaign();
    if (name == "mission") {
        if (studio_.session().vehicleType() != VehicleType::Multirotor)
            return failedStudy(studies::kMission, "Run Mission needs the multirotor spec with a mission block. Switch the vehicle type to Multirotor first.");
        return studies::mission(spec);
    }
    return failedStudy(name, "unknown study");
}

bool AnalysisController::run(const QString& name)
{
    bool known = false;
    for (const Entry& e : kEntries) known = known || name == e.cli;
    if (!known) return false;
    QApplication::setOverrideCursor(Qt::WaitCursor);  // the studies are synchronous, a long one must not look frozen
    QElapsedTimer clock;
    clock.start();
    const StudyResult r = compute(name);
    const qint64 ms = clock.elapsed();
    QApplication::restoreOverrideCursor();
    if (!studio_.showStudy(r)) return false;
    if (name == "bench-campaign") report_ = r;
    studio_.log(DiagnosticViewer::Info, QString("Study %1 done in %2 ms").arg(r.name).arg(ms));
    return true;
}

void AnalysisController::showReport()
{
    if (!hasReport()) {
        studio_.log(DiagnosticViewer::Warning, "No report yet. Run Bench Campaign first.");
        return;
    }
    studio_.showStudy(report_);
}

void AnalysisController::refreshOpen()
{
    QTabWidget* tabs = studio_.window().centreTabs();
    for (int i = tabs->count() - 1; i >= 1; --i) {
        const auto* tab = qobject_cast<StudyTab*>(tabs->widget(i));
        if (!tab || !tab->result().followsVehicle) continue;
        const QString title = tab->result().name;
        for (const Entry& e : kEntries)
            if (title == e.title) studio_.showStudy(compute(e.cli), false);
    }
}

#include "selftest.hpp"

#include "aether/fixedwing.hpp"
#include "aether/flight.hpp"
#include "analysiscontroller.hpp"
#include "bestspeeds.hpp"
#include "diagnosticviewer.hpp"
#include "mainwindow.hpp"
#include "paramtable.hpp"
#include "paths.hpp"
#include "studio.hpp"

#include <QAbstractButton>
#include <QApplication>
#include <QAction>
#include <QDockWidget>
#include <QEventLoop>
#include <QTabBar>
#include <QTabWidget>
#include <QTimer>
#include <QTreeWidget>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>

using nlohmann::json;

namespace selftest {
namespace {
int failed = 0;
}
void check(bool ok, const QString& name, const QString& detail)
{
    std::printf("%s: %s%s\n", ok ? "PASS" : "FAIL", name.toUtf8().constData(),
                detail.isEmpty() ? "" : (" (" + detail + ")").toUtf8().constData());
    if (!ok) ++failed;
}
int failures() { return failed; }
}  // namespace selftest

namespace {
using selftest::check;

double liveValue(VehicleModel* m, const QString& node, const QString& key)
{
    for (const Param& p : m->live(node))
        if (p.key == "live|" + key) return p.value;
    return std::nan("");
}

const char* typeName(VehicleType t)
{
    return t == VehicleType::Multirotor ? "multirotor" : t == VehicleType::Plane ? "fixed wing" : "VTOL";
}

// the pack power node of the vehicle (the VTOL shows it on the vehicle node)
QString powerNode(VehicleType t) { return t == VehicleType::Vtol ? "vehicle" : "pack"; }

void testVehicle(Studio& st, VehicleType t)
{
    Session& s = st.session();
    const QString n = typeName(t);
    int errors = 0;
    const QMetaObject::Connection counter =
        QObject::connect(&s, &Session::message, &s, [&errors](int sev, const QString&) { errors += sev == DiagnosticViewer::Error; });

    check(st.setVehicle(t, 4), n + ": model builds from its demo spec");
    VehicleModel* m = s.model();
    check(m && m->type() == t && !m->layout().blocks.isEmpty(), n + ": diagram has blocks", QString::number(m->layout().blocks.size()) + " blocks");

    s.runFor(0, 0.1);  // launches the VTOL, leaves the run paused
    for (int i = 0; i < 300; ++i) s.advance(0.1);
    check(errors == 0, n + ": 300 steps, no exception, no Error line");
    QObject::disconnect(counter);
    check(st.sampleCount() > 0, n + ": scopes received samples", QString::number(st.sampleCount()) + " samples");
    check(m->soc() < 1.0, n + ": SOC went down", QString("SOC %1").arg(m->soc(), 0, 'f', 4));

    const QMap<QString, QString> labels = m->wireLabels();
    bool allLabels = true;
    for (const WireDef& w : m->layout().wires) allLabels = allLabels && !labels.value(w.id).trimmed().isEmpty();
    check(allLabels && labels.size() == m->layout().wires.size(), n + ": every wire has a non-empty label");
    bool noDashes = true;
    for (const QString& l : labels) noDashes = noDashes && !l.contains("--");
    check(noDashes, n + ": every wire label shows record values after 300 steps");

    // changing a control changes the record
    const double p0 = liveValue(m, powerNode(t), "p_pack_in"), i0 = liveValue(m, powerNode(t), "i_pack");
    st.setControl("ctl|payload_kg", 0.4);
    s.advance(0.1);
    const double p1 = liveValue(m, powerNode(t), "p_pack_in"), i1 = liveValue(m, powerNode(t), "i_pack");
    check(p1 > p0 && (t == VehicleType::Vtol || i1 > i0), n + ": payload 0.4 kg raises pack power",
          QString("p_pack_in %1 W to %2 W").arg(p0, 0, 'f', 1).arg(p1, 0, 'f', 1));

    // editing a component parameter rebuilds the model
    const QString pk = "spec|motor|R_phase";
    VehicleModel* before = m;
    const double rOld = s.spec().at("motor").at("R_phase").get<double>();
    check(st.editSpec("motor", "R_phase", rOld * 2), n + ": editing motor R_phase is accepted");
    m = s.model();
    check(m != before && std::abs(m->soc() - 1.0) < 1e-12, n + ": the model was rebuilt with a full pack");
    check(std::abs(s.spec().at("motor").at("R_phase").get<double>() - rOld * 2) < 1e-12, n + ": the in-memory spec has the new value");
    check(m->controlValues().value("payload_kg") == 0.4, n + ": controls are kept over the rebuild");

    // broken specs are refused and the model stays
    json broken = s.spec();
    broken.erase("motor");
    QString err;
    VehicleModel* keep = s.model();
    check(!s.applySpec(broken, &err) && s.model() == keep && !err.isEmpty(), n + ": a spec without a motor is refused", err);
    check(!s.loadSpecFile("C:/does/not/exist.json", &err) && s.model() == keep, n + ": a missing file is refused");

    // reset restores a full pack
    s.reset();
    check(std::abs(s.model()->soc() - 1.0) < 1e-12 && s.model()->time() == 0.0 && !s.model()->hasRecord(), n + ": Reset gives a full pack and time zero");
    check(s.run() == Session::Run::Ready, n + ": Reset leaves the run Ready");
}

// The real timer: Run on the VTOL (launched from the ground) for half a second of wall time.
void testTimer(Studio& st)
{
    Session& s = st.session();
    s.selectVehicle(VehicleType::Vtol, 4);
    QEventLoop loop;
    QTimer::singleShot(600, &loop, &QEventLoop::quit);
    s.start();
    loop.exec();
    const bool running = s.run() == Session::Run::Running;
    s.pause();
    check(running && s.model()->time() > 0.2 && s.model()->time() < 1.5 && s.model()->status() == "CLIMB",
          "timer: 600 ms of Run advance the VTOL clock by one step per 50 ms tick, from the ground into CLIMB",
          QString("t = %1 s, %2").arg(s.model()->time(), 0, 'f', 2).arg(s.model()->status()));
    check(s.run() == Session::Run::Paused, "timer: Pause stops the clock");
}

// Warnings reach the Diagnostic Viewer once when they appear and once when they clear; an end of flight is one Error and pauses.
void testWarnings(Studio& st)
{
    Session& s = st.session();
    s.selectVehicle(VehicleType::Multirotor, 4);
    DiagnosticViewer* dv = st.window().diagnostics();
    dv->clear();
    // lines of the Diagnostic Viewer with this severity word and message start
    auto count = [dv](const QString& severity, const QString& prefix = {}) {
        int n = 0;
        for (int i = 0; i < dv->topLevelItemCount(); ++i)
            n += dv->topLevelItem(i)->text(1) == severity && dv->topLevelItem(i)->text(2).startsWith(prefix);
        return n;
    };
    st.setControl("ctl|payload_kg", 5.4);
    s.runFor(5, 0.1);
    const int appeared = count("Warning");
    for (int i = 0; i < 20; ++i) s.advance(0.1);
    check(appeared >= 1 && count("Warning") == appeared, "multirotor: warnings of the record are logged once, not on every tick",
          QString("%1 warning line(s) after 50 steps, still %2 after 70").arg(appeared).arg(count("Warning")));
    st.setControl("ctl|payload_kg", 0.0);
    s.advance(0.1);
    check(count("Info", "Cleared:") == appeared, "multirotor: a warning is logged once more when it clears");
    st.setControl("ctl|payload_kg", 50.0);
    s.advance(0.1);
    s.advance(0.1);
    check(count("Error") == 1 && s.run() == Session::Run::Paused && s.model()->endState() == EndState::Failed,
          "multirotor: thrust unreachable is one Error line and pauses the run", s.model()->reason());
}

void testMissions(Studio& st)
{
    Session& s = st.session();
    for (VehicleType t : {VehicleType::Multirotor, VehicleType::Plane, VehicleType::Vtol}) {
        s.selectVehicle(t, 4);
        QString err;
        check(s.loadSpecFile(paths::demoSpecPath(t), &err), QString("mission file %1 loads as %2").arg(paths::demoSpecName(t), typeName(t)), err);
    }
    s.selectVehicle(VehicleType::Multirotor, 4);
    QString err;
    check(!s.loadSpecFile(paths::demoSpecPath(VehicleType::Plane), &err), "the fixed-wing spec is refused as a multirotor", err);
    check(s.selectVehicle(VehicleType::Multirotor, 6) && s.model()->layout().blocks[1].name == "ESC x6", "6 rotors: the chain blocks say x6");
}

void testTable()
{
    json spec = {{"motor", {{"k_e", 0.0106}, {"foo_bar", 3.5}, {"name", "x"}}}};
    const QVector<Param> p = paramtable::specParams(spec, "motor", "Motor");
    bool known = false, raw = false;
    for (const Param& q : p) {
        known = known || (q.key == "spec|motor|k_e" && q.unit == "V s/rad" && q.label.startsWith("Back-EMF"));
        raw = raw || (q.key == "spec|motor|foo_bar" && q.label == "foo_bar" && q.unit.isEmpty());
    }
    check(known && raw && p.size() == 2, "parameter table: known key has label and unit, unknown numeric key keeps its raw name, strings are skipped");
}

// The numbers of the multirotor screenshot (wind 8 m/s, gust 0.3, 30 s) from the sim layer directly and through the app.
void compareNumbers(Studio& st)
{
    Session& s = st.session();
    s.selectVehicle(VehicleType::Multirotor, 4);
    st.setControl("ctl|wind_ms", 8);
    st.setControl("ctl|gust", 0.3);
    s.runFor(30, 0.1);

    std::ifstream in{std::filesystem::path(paths::demoSpecPath(VehicleType::Multirotor).toStdWString())};
    aether::LiveFlight direct(json::parse(in), 4);
    direct.controls.wind_ms = 8;
    direct.controls.gust = 0.3;
    for (int i = 0; i < 300; ++i) direct.step(0.1);
    const aether::FlightRecord& d = *direct.last;
    VehicleModel* m = s.model();
    const double uApp = liveValue(m, "pack", "u_dc"), iApp = liveValue(m, "pack", "i_pack"), tApp = liveValue(m, "airframe", "tilt_deg");
    std::printf("INFO: direct sim record t=%.1f s: u_dc=%.4f V, i_pack=%.4f A, tilt_deg=%.4f deg\n", d.t, d.u_dc, d.i_pack, d.tilt_deg);
    std::printf("INFO: app inspector values: u_dc=%.4f V, i_pack=%.4f A, tilt_deg=%.4f deg\n", uApp, iApp, tApp);
    check(std::abs(uApp - d.u_dc) < 1e-9 && std::abs(iApp - d.i_pack) < 1e-9 && std::abs(tApp - d.tilt_deg) < 1e-9,
          "app shows the same u_dc, i_pack, tilt_deg as the sim layer called directly");
    QString label = m->wireLabels().value("w_pack_esc");
    check(label.contains(QString::number(d.u_dc, 'f', 1)) && label.contains(QString::number(d.i_pack, 'f', 1)),
          "wire label shows the same numbers", label.replace('\n', ' '));
}

// Item 4: before the first step nothing is invented, the mass is real. Item 7: the two marked speeds. Items 5 and 9: tabs and docks.
void testPolish(Studio& st)
{
    Session& s = st.session();
    auto live = [](VehicleModel* m, const QString& node, const QString& key) {
        for (const Param& p : m->live(node))
            if (p.key == "live|" + key) return p;
        return Param();
    };

    for (VehicleType t : {VehicleType::Multirotor, VehicleType::Plane, VehicleType::Vtol}) {
        s.selectVehicle(t, 4);
        VehicleModel* m = s.model();
        const Param eta = live(m, "vehicle", t == VehicleType::Plane ? "eta_overall" : t == VehicleType::Vtol ? "p_pack_in" : "eta_total");
        const Param mass = live(m, "airframe", "mass_kg");
        const Param endur = live(m, "vehicle", "endurance_left_s");
        check(!m->hasRecord() && !eta.hasValue && (t == VehicleType::Vtol || !endur.hasValue) && mass.hasValue && mass.value > 0.1,
              QString("%1: before the first step the record values (efficiency, endurance, power) show no value, the mass is the real one").arg(typeName(t)),
              QString("mass %1 kg").arg(mass.value, 0, 'f', 3));
        if (t == VehicleType::Multirotor) {
            s.runFor(1, 0.1);
            s.reset();
            check(!live(s.model(), "vehicle", "eta_total").hasValue && live(s.model(), "vehicle", "mass_kg").hasValue, "multirotor: after Reset the same: no value for the efficiency, the real mass");
        }
    }

    // the two speeds of the Power Curve tab are the ported function applied to sweep_power()
    for (double headwind : {0.0, 8.0}) {
        s.selectVehicle(VehicleType::Plane, 4);
        st.setControl("ctl|headwind_ms", headwind);
        CurveData cd;
        s.model()->curve(cd);
        std::ifstream in{std::filesystem::path(paths::demoSpecPath(VehicleType::Plane).toStdWString())};
        aether::LiveCruise direct(json::parse(in));
        direct.controls.headwind_ms = headwind;
        const aether::Sweep sw = direct.sweep_power(20);
        const BestSpeeds b = bestSpeeds(sw, headwind);
        check(b.ok && cd.hasBest && cd.vBestEndurance == b.vEndurance && cd.pBestEndurance == b.pEndurance && cd.vBestRange == b.vRange && cd.pBestRange == b.pRange &&
                  live(s.model(), "vehicle", "v_best_range").value == b.vRange && live(s.model(), "vehicle", "p_best_endurance").value == b.pEndurance,
              QString("fixed wing, headwind %1 m/s: marked best speeds equal bestSpeeds() on sweep_power(20), the inspector shows them").arg(headwind),
              QString("endurance %1 m/s at %2 W, range %3 m/s at %4 W").arg(b.vEndurance, 0, 'f', 2).arg(b.pEndurance, 0, 'f', 1).arg(b.vRange, 0, 'f', 2).arg(b.pRange, 0, 'f', 1));
        if (headwind == 0.0) {
            const aether::Airframe af = direct.airframe();
            const double w = direct.total_mass() * aether::G, rho = aether::air_density(0, 15);
            const double ar = af.span_m * af.span_m / af.wing_area_m2;
            const double vmd = std::sqrt(2 * w / (rho * af.wing_area_m2 * std::sqrt(M_PI * af.oswald_e * ar * af.cd0)));
            std::printf("INFO: fixed wing demo, sweep 20 points: V_md by hand %.2f m/s, best endurance %.2f m/s, best range (no wind) %.2f m/s, stall %.2f m/s\n", vmd,
                        b.vEndurance, b.vRange, sw.v_stall_ms);
        }
    }
    s.selectVehicle(VehicleType::Multirotor, 4);

    // close buttons and the Scopes dock
    QTabWidget* tabs = st.window().centreTabs();
    QDockWidget* scopes = st.window().findChild<QDockWidget*>("dockScopes");
    st.analysis()->run("operating-point");
    st.analysis()->run("chain-sweep");
    bool buttons = tabs->count() == 4;
    for (int i = 0; i < tabs->count(); ++i) {
        QWidget* b = tabs->tabBar()->tabButton(i, QTabBar::RightSide);
        buttons = buttons && ((i < 2) ? b == nullptr : (b && b->size() == QSize(16, 16)));
    }
    check(buttons && scopes->isHidden(), "study tabs carry the one neutral close button, live tabs have none; opening a study hides the Scopes dock");
    tabs->setCurrentIndex(0);
    check(!scopes->isHidden(), "back on the Model tab the Scopes dock is back");
    tabs->setCurrentIndex(2);
    scopes->close();  // by hand: the study did not hide it
    tabs->setCurrentIndex(0);
    check(scopes->isHidden(), "a Scopes dock the user closed by hand stays closed when a live tab is shown again");
    scopes->show();
    st.analysis()->run("mission");
    tabs->setCurrentIndex(1);
    check(!scopes->isHidden(), "Forces tab (live): Scopes dock back after a study hid it");
    const int before = tabs->count();
    static_cast<QAbstractButton*>(tabs->tabBar()->tabButton(tabs->count() - 1, QTabBar::RightSide))->click();
    check(tabs->count() == before - 1, "a click on the close button of a study tab closes that tab");
    while (tabs->count() > 2) {
        delete tabs->widget(tabs->count() - 1);  // leave only the live tabs
    }
}

// The visual pass: labels never cut (1), no zero shown as a result in a CANNOT HOLD record (2), warnings in the status
// bar (4), --bottom (5), badges narrower than their block (8).
void testVisual(Studio& st)
{
    Session& s = st.session();
    MainWindow& w = st.window();
    QStringList overflow;
    auto badges = [&](const QString& where) {
        for (const QString& o : w.canvas()->badgeOverflows()) overflow << where + " " + o;
    };

    // 1: every node of every vehicle, the bench node too
    QStringList cut;
    int nodes = 0, widest = 0;
    for (VehicleType t : {VehicleType::Multirotor, VehicleType::Plane, VehicleType::Vtol}) {
        s.selectVehicle(t, 4);
        QStringList ids;
        for (const NodeDef& n : s.model()->layout().nodes) ids << n.id;
        ids << "bench";
        for (const QString& id : ids) {
            st.showNode(id);
            ++nodes;
            widest = std::max(widest, w.inspector()->minimumWidth());
            if (w.inspector()->anyElided() || w.inspector()->minimumWidth() > 300) cut << QString("%1/%2").arg(typeName(t), id);
        }
    }
    check(cut.isEmpty(), "Property Inspector: no label or value is cut for any node of the three vehicles, the dock needs at most 300 px", QString("%1 nodes checked, widest minimum width %2 px (limit 300), cut: %3").arg(nodes).arg(widest).arg(cut.join(", ")));

    // 8, normal flight of each vehicle
    for (VehicleType t : {VehicleType::Multirotor, VehicleType::Plane, VehicleType::Vtol}) {
        s.selectVehicle(t, 4);
        s.runFor(0, 0.1);
        for (int i = 0; i < 300; ++i) s.advance(0.1);
        badges(QString("%1 flying").arg(typeName(t)));
    }
    s.selectVehicle(VehicleType::Vtol, 4);
    s.runFor(600, 0.1);  // to the end of the mission
    badges("VTOL at the end");
    check(s.model()->endState() != EndState::Flying, "VTOL: the mission runs to its end", s.model()->status());

    // 4: warnings in the status bar
    s.selectVehicle(VehicleType::Multirotor, 4);
    st.setControl("ctl|payload_kg", 5);
    s.runFor(10, 0.1);
    badges("multirotor with warnings");
    QStringList names;
    for (const Warning& wn : s.model()->warnings()) names << wn.text;
    bool all = !names.isEmpty();
    for (const QString& n : names) all = all && w.statusText().contains(n);
    const QFontMetrics fm(QApplication::font());
    const QString two = "motor over-current, low thrust headroom (<1.3x)";
    const QString tight = MainWindow::warningsText({"motor over-current", "low thrust headroom (<1.3x)", "tip"}, fm, fm.horizontalAdvance("motor over-current +2 more"));
    check(all && w.statusText().contains("FLYING") &&
              MainWindow::warningsText({"motor over-current", "low thrust headroom (<1.3x)"}, fm, 1 << 20) == two && tight == "motor over-current +2 more",
          "status bar names the active warnings after the status, and shows the first and \"+N more\" when they do not fit",
          w.statusText().simplified() + " | tight: " + tight);

    // 2: the aircraft cannot hold from the first step
    s.selectVehicle(VehicleType::Plane, 4);
    st.setControl("ctl|airspeed_ms", 60);
    s.advance(0.1);
    VehicleModel* m = s.model();
    badges("plane cannot hold");
    bool holds = m->status() == "CANNOT HOLD";
    bool zeros = false, real = false;
    for (const QString& l : m->wireLabels()) zeros = zeros || l.contains(" 0.000 kg/m3") || l.contains("rho 0.000");
    for (const QString& b : m->badges()) zeros = zeros || b.startsWith("0.00 kg");
    for (const QString id : {"vehicle", "pack", "cell", "inverter", "motor", "propeller", "airframe", "environment"})
        for (const Param& p : m->live(id)) {
            if (p.key == "live|mass_kg") real = p.hasValue && p.value > 0.5;
            if (p.key == "live|rho") zeros = zeros || !p.hasValue || p.value < 1.0;
            if (p.key == "live|u_dc" || p.key == "live|rpm" || p.key == "live|i_pack") zeros = zeros || p.hasValue;  // chain values: no data
        }
    check(holds && !zeros && real && !std::isfinite(m->enduranceS()) && m->wireLabels().value("w_env_air").contains("rho 1.2"),
          "plane that cannot hold from the first step: no zero mass or air density anywhere, chain values show --",
          m->wireLabels().value("w_env_air") + ", " + m->badges().value("airframe"));

    // 5
    w.show();
    QApplication::processEvents();
    // the front tab of the bottom dock area: the tab bar that holds "Diagnostic Viewer"
    auto front = [&]() {
        for (QTabBar* bar : w.findChildren<QTabBar*>())
            for (int i = 0; i < bar->count(); ++i)
                if (bar->tabText(i) == "Diagnostic Viewer") return bar->tabText(bar->currentIndex());
        return QString();
    };
    const bool a = w.showBottom("Diagnostics");
    QApplication::processEvents();
    const QString f1 = front();
    const bool b = w.showBottom("scopes");
    QApplication::processEvents();
    const QString f2 = front();
    const bool diagFront = f1 == "Diagnostic Viewer", scopesFront = f2 == "Scopes";
    w.hide();
    check(a && b && diagFront && scopesFront && !w.showBottom("nonsense"), "--bottom: Diagnostics and Scopes each come to the front, another name is refused",
          QString("front after Diagnostics: %1, after scopes: %2").arg(f1, f2));

    // 8
    check(overflow.isEmpty(), "every badge is narrower than its block minus 8 px (normal flight, warnings, cannot hold, VTOL at the end)", overflow.join("; "));
}
}  // namespace

int runSelfTest()
{
    paths::init();
    MainWindow win;
    win.setPersistLayout(false);
    Studio st(win);
    testTable();
    for (VehicleType t : {VehicleType::Multirotor, VehicleType::Plane, VehicleType::Vtol}) testVehicle(st, t);
    testMissions(st);
    testWarnings(st);
    testTimer(st);
    compareNumbers(st);
    testPolish(st);
    testVisual(st);
    runStudyTests(st);
    runBenchTests(st);
    runSerialTests(st);
    runBridgeTests(st);
    const int failures = selftest::failures();
    std::printf("%s: %d failed check(s)\n", failures ? "FAILED" : "ALL PASSED", failures);
    return failures ? 1 : 0;
}

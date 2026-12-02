// Self-test of the HARDWARE tab: the Qt TCP client and server over loopback against the local virtual bench.
#include "selftest.hpp"

#include "benchlink.hpp"
#include "benchserver.hpp"
#include "diagnosticviewer.hpp"
#include "hardwarecontroller.hpp"
#include "mainwindow.hpp"
#include "shadowrun.hpp"
#include "studio.hpp"
#include "studytab.hpp"

#include "aether/emulator.hpp"

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QEventLoop>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QHostAddress>
#include <QTabWidget>
#include <QTcpServer>
#include <QThread>
#include <QTimer>
#include <QTreeWidget>
#include <cmath>
#include <future>
#include <memory>

using selftest::check;

namespace {
// A BenchServer in a thread of its own: the client of the test blocks the main thread while it waits.
struct ServerThread : QThread {
    BenchServer* server = nullptr;  // lives in this thread, only its atomic getters are used from outside
    quint16 port = 0;

    ServerThread(aether::WireMode m, const aether::VirtualBenchParams& p) : mode_(m), params_(p)
    {
        start();
        server = ready_.get_future().get();
        port = server->port();
    }
    ~ServerThread() override
    {
        quit();
        wait();
    }

protected:
    void run() override
    {
        BenchServer s(mode_, params_);
        s.listen(0);
        ready_.set_value(&s);
        exec();
    }

private:
    aether::WireMode mode_;
    aether::VirtualBenchParams params_;
    std::promise<BenchServer*> ready_;
};

aether::VirtualBenchParams quiet()
{
    aether::VirtualBenchParams p;
    p.noise_i_dc_std = p.noise_rpm_std = p.noise_v_std = p.noise_temp_std = 0.0;
    return p;
}

const char* modeName(aether::WireMode m) { return m == aether::WireMode::Ascii ? "ASCII" : "JSON"; }

// What an ASCII frame can carry: u_bus 0.01 V, i_dc 0.001 A, rpm 0.1 rpm, temp_c 0.1 degC
aether::Telemetry throughAscii(const aether::Telemetry& t)
{
    return aether::decode_ascii_telemetry(aether::encode_ascii_telemetry(t.u_bus, t.i_dc, t.rpm, t.temp_c, t.status));
}

bool same(const aether::Telemetry& a, const aether::Telemetry& b)
{
    return a.u_bus == b.u_bus && a.i_dc == b.i_dc && a.rpm == b.rpm && a.temp_c == b.temp_c && a.status == b.status;
}

void testRoundTrip(aether::WireMode mode)
{
    ServerThread srv(mode, quiet());
    TcpBench tcp("127.0.0.1", srv.port, mode);
    aether::VirtualBench local(quiet());
    local.connect();
    tcp.connect();
    bool equal = true;
    int n = 0;
    for (double duty : {0.2, 0.35, 0.5, 0.75, 1.0, 0.0}) {
        const aether::Telemetry a = tcp.command_and_read(duty, 24.0);
        aether::Telemetry b = local.command_and_read(duty, 24.0);
        if (mode == aether::WireMode::Ascii) b = throughAscii(b);
        equal = equal && same(a, b);
        ++n;
    }
    check(equal, QString("TCP loopback, %1: command_and_read equals the local virtual bench (noise off), %2 points, all 5 fields").arg(modeName(mode)).arg(n),
          mode == aether::WireMode::Ascii ? "local value rounded to the ASCII frame: 0.01 V, 0.001 A, 0.1 rpm, 0.1 degC" : "exact, doubles travel as repr text");

    const int before = srv.server->requests();
    bool refused = false;
    try {
        tcp.command_duty(std::nan(""), 24.0);
    } catch (const aether::ProtocolError&) {
        refused = true;
    }
    QThread::msleep(100);
    check(refused && srv.server->requests() == before, QString("TCP, %1: a NaN duty is refused before anything is sent").arg(modeName(mode)));
    tcp.disconnect();
    QThread::msleep(100);
    check(srv.server->lastDuty() == 0.0, QString("TCP, %1: disconnect leaves the bench at duty 0").arg(modeName(mode)));
}

void waitFor(QObject* sender, const char* signal, int timeoutMs)
{
    QEventLoop loop;
    QObject::connect(sender, signal, &loop, SLOT(quit()));
    QTimer::singleShot(timeoutMs, &loop, &QEventLoop::quit);
    loop.exec();
}

// The Shadow Run tab, or nullptr
StudyTab* shadowTab(Studio& st)
{
    QTabWidget* tabs = st.window().centreTabs();
    for (int i = 1; i < tabs->count(); ++i)
        if (tabs->tabText(i) == "Shadow Run") return qobject_cast<StudyTab*>(tabs->widget(i));
    return nullptr;
}

// the virtual bench, plus: Stop is pressed after `stopAfter` telemetry reads, and the last commanded duty is kept
struct StoppingBench : aether::BenchInterface {
    aether::VirtualBench inner;
    std::atomic<bool>& stop;
    int stopAfter, reads = 0;
    double lastDuty = -1;
    StoppingBench(std::atomic<bool>& s, int n) : stop(s), stopAfter(n) {}
    void connect() override { inner.connect(); }
    void disconnect() override { inner.disconnect(); }
    void command_duty(double d, double u) override { lastDuty = d; inner.command_duty(d, u); }
    aether::Telemetry read_telemetry() override
    {
        if (++reads == stopAfter) stop = true;
        return inner.read_telemetry();
    }
};

void testShadowAndStop(Studio& st)
{
    HardwareController* hw = st.hardware();
    MainWindow& w = st.window();
    hw->setTestHooks([](int) {}, {}, true);  // the arming wait of a real bench costs no wall time against a virtual bench

    // same run, TCP loopback against local, same seed: identical grades (JSON carries full doubles)
    {
        ServerThread srv(aether::WireMode::Json, aether::VirtualBenchParams());
        TcpBench tcp("127.0.0.1", srv.port, aether::WireMode::Json);
        tcp.connect();
        aether::VirtualBench local;
        local.connect();
        const std::atomic<bool> never{false};
        const ShadowOutcome a = runShadow(tcp, ShadowSettings(), false, never);
        const ShadowOutcome b = runShadow(local, ShadowSettings(), false, never);
        bool equalRuns = a.error.isEmpty() && b.error.isEmpty() && a.grades.size() == 3 && a.grades.size() == b.grades.size() && a.t.size() == b.t.size() && a.verdict == b.verdict;
        for (int i = 0; equalRuns && i < a.grades.size(); ++i)
            equalRuns = a.grades[i].signal == b.grades[i].signal && a.grades[i].bias == b.grades[i].bias && a.grades[i].scatter == b.grades[i].scatter &&
                   a.grades[i].n == b.grades[i].n && a.grades[i].systematic == b.grades[i].systematic;
        check(equalRuns, "shadow run over the TCP loopback gives the same grades as the same run on the local virtual bench",
              a.grades.isEmpty() ? QString("no grades") : QString("%1 rows, i_dc bias %2 A, scatter %3 A").arg(a.nRows).arg(a.grades[0].bias, 0, 'f', 4).arg(a.grades[0].scatter, 0, 'f', 4));
        tcp.disconnect();
    }

    // Stop on the virtual bench: the stop flag goes up after 3 reads, so exactly 3 rows come back, the tab shows them
    {
        std::atomic<bool> stop{false};
        StoppingBench vb(stop, 3);
        vb.connect();
        const ShadowOutcome o = runShadow(vb, ShadowSettings(), false, stop);
        const bool shown = st.showStudy(shadowStudy(o, "virtual bench (in process)", true));
        StudyTab* tab = shadowTab(st);
        const int rows = tab ? tab->result().plots.value(0).series.value(0).x.size() : 0;
        check(shown && o.stopped && o.error.isEmpty() && o.t.size() == 3 && rows == 3 && vb.lastDuty == 0.0 &&
                  tab->result().note.startsWith("Run stopped by the user at t = 1.5 s"),
              "Stop during a shadow run on the virtual bench: 3 rows shown, the bench's last commanded duty is 0",
              QString("%1 rows, last duty %2, note \"%3\"").arg(o.t.size()).arg(vb.lastDuty).arg(tab ? tab->result().note.section('\n', 0, 0) : QString()));
    }

    // the controller: connect to a loopback bench through the toolstrip widgets, Stop in the middle of a run
    ServerThread srv(aether::WireMode::Json, aether::VirtualBenchParams());
    w.benchCombo()->setCurrentIndex(1);
    w.wireCombo()->setCurrentIndex(1);
    w.hostEdit()->setText("127.0.0.1");
    w.portSpin()->setValue(srv.port);
    w.actions().connectHw->trigger();
    check(hw->connected() && hw->tcp() && w.actions().shadowRun->isEnabled() && !w.actions().connectHw->isEnabled(), "Connect on the TCP bench: link up, Shadow Run enabled, Connect disabled");

    // the safety dialog: Cancel is the default button, lists the four points, and Cancel sends nothing
    const int req0 = srv.server->requests();
    QString dialogText;
    bool cancelIsDefault = false;
    QTimer::singleShot(300, [&] {
        auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        if (!box) return;
        dialogText = box->informativeText();
        cancelIsDefault = box->defaultButton() == box->button(QMessageBox::Cancel);
        box->button(QMessageBox::Cancel)->click();
    });
    const bool started = hw->startShadow();
    bool allPoints = true;
    for (const char* p : {"under 60 V DC", "Motor clamped, no propeller, brake or fan load", "LiPo charged in a fireproof bag and never unattended", "Current sensing on the DC bus before anything spins"})
        allPoints = allPoints && dialogText.contains(p);
    check(!started && cancelIsDefault && allPoints && srv.server->requests() == req0 && !hw->running(),
          "first shadow run on a TCP bench: modal checklist with the 4 points, Cancel is the default, Cancel sends nothing");

    hw->skipSafetyDialogForLoopback(true);  // internal flag, loopback only
    QTimer::singleShot(900, hw, [hw] { hw->stopShadow(); });
    const bool go = hw->startShadow();
    waitFor(hw, SIGNAL(shadowFinished(bool)), 8000);
    QThread::msleep(150);
    StudyTab* tcpTab = shadowTab(st);
    const int tcpRows = tcpTab ? tcpTab->result().plots.value(0).series.value(0).x.size() : 0;
    check(go && !hw->running() && srv.server->requests() > req0 && srv.server->lastDuty() == 0.0 && tcpRows > 0 &&
              tcpTab->result().note.startsWith("Run stopped by the user at t = "),
          "Stop during a shadow run on the TCP bench ends it, the bench's last commanded duty is 0, the tab shows the rows so far",
          QString("%1 requests reached the bench, last duty %2, %3 rows in the tab").arg(srv.server->requests() - req0).arg(srv.server->lastDuty()).arg(tcpRows));
    check(hw->connected(), "after Stop the link is still up");

    w.actions().disconnectHw->trigger();
    QThread::msleep(150);
    check(!hw->connected() && srv.server->lastDuty() == 0.0 && w.actions().connectHw->isEnabled(), "Disconnect closes the link, the bench is at duty 0");
}

void testClosedPort(Studio& st)
{
    quint16 closed = 0;
    {
        QTcpServer probe;
        probe.listen(QHostAddress::LocalHost, 0);
        closed = probe.serverPort();
    }
    bool threw = false;
    QString what;
    try {
        TcpBench t("127.0.0.1", closed, aether::WireMode::Ascii, 1000);
        t.connect();
    } catch (const aether::ConnectionError& e) {
        threw = true;
        what = e.what();
    }
    check(threw && what.contains("127.0.0.1") && what.contains(QString::number(closed)), "connecting to a closed port: ConnectionError that names host and port", what);

    MainWindow& w = st.window();
    w.benchCombo()->setCurrentIndex(1);
    w.portSpin()->setValue(closed);
    DiagnosticViewer* dv = w.diagnostics();
    dv->clear();
    w.actions().connectHw->trigger();
    bool errorLine = false;
    for (int i = 0; i < dv->topLevelItemCount(); ++i) errorLine = errorLine || (dv->topLevelItem(i)->text(1) == "Error" && dv->topLevelItem(i)->text(2).contains("Cannot connect"));
    check(!st.hardware()->connected() && errorLine, "Connect to a closed port from the toolstrip: not connected, Error line in the Diagnostic Viewer, no crash");
    w.benchCombo()->setCurrentIndex(0);
}
}  // namespace

void runBenchTests(Studio& st)
{
    testRoundTrip(aether::WireMode::Ascii);
    testRoundTrip(aether::WireMode::Json);
    testClosedPort(st);
    testShadowAndStop(st);
}

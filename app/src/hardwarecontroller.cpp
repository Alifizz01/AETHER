#include "hardwarecontroller.hpp"

#include "benchlink.hpp"
#include "benchstatus.hpp"
#include "serialbench.hpp"
#include "diagnosticviewer.hpp"
#include "mainwindow.hpp"
#include "studio.hpp"

#include "aether/emulator.hpp"

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QThread>

using aether::ConnectionError;

namespace {
// The owner's rule for this project, verbatim, then the one extra check of SPEC-1.
const char* const kChecklist =
    "1. Low voltage only, under 60 V DC.\n"
    "2. Motor clamped, no propeller, brake or fan load.\n"
    "3. LiPo charged in a fireproof bag and never unattended.\n"
    "4. Current sensing on the DC bus before anything spins.";

struct Knob {
    const char* key;
    const char* label;
    const char* unit;
    double lo, hi;
    int decimals;
    double ShadowSettings::*member;
};
// Limits keep the guards of shadow_run intact: the bus stays under 60 V, the throttle steps stay at most 0.1 per tick.
const Knob kKnobs[] = {
    {"dt", "Tick (dt)", "s", 0.05, 5.0, 2, &ShadowSettings::dt},
    {"u_bus", "Bus voltage command (u_bus)", "V", 0.0, 59.0, 1, &ShadowSettings::uBus},
    {"i_limit", "Over-current stop (i_limit)", "A", 0.5, 60.0, 1, &ShadowSettings::iLimit},
    {"max_step", "Max throttle rise (max_step)", "per tick", 0.01, 0.1, 2, &ShadowSettings::maxStep},
    {"duty_gain", "ESC duty gain (duty_gain)", "", 0.1, 2.0, 3, &ShadowSettings::dutyGain},
    {"r_source", "Supply resistance (r_source)", "ohm", 0.0, 1.0, 3, &ShadowSettings::rSource},
    {"ceiling", "Throttle ceiling", "", 0.05, 1.0, 2, &ShadowSettings::ceiling},  // real benches only
};
}  // namespace

const char* HardwareController::safetyText() { return kChecklist; }

HardwareController::HardwareController(Studio& studio) : QObject(&studio), studio_(studio)
{
    const MainWindow::Actions& a = studio.window().actions();
    connect(a.connectHw, &QAction::triggered, this, [this] { connectBench(); });
    connect(a.disconnectHw, &QAction::triggered, this, [this] { disconnectBench(); });
    connect(a.shadowRun, &QAction::triggered, this, [this] { startShadow(); });
    connect(a.stopShadow, &QAction::triggered, this, [this] { stopShadow(); });
    connect(studio.window().benchCombo(), &QComboBox::currentIndexChanged, this, [this] {
        if (studio_.window().benchCombo()->currentIndex() == 2 && !connected()) refreshPorts();
        updateUi();
    });
    connect(studio.window().serialRefreshButton(), &QPushButton::clicked, this, [this] { refreshPorts(); });
    monitor_.setInterval(200);
    connect(&monitor_, &QTimer::timeout, this, [this] { pollMonitor(); });
    refreshPorts();
    updateUi();
}

// Whatever happens to the window, a bench that is still connected gets throttle 0 before the link goes.
HardwareController::~HardwareController()
{
    stopAndJoin();
    if (bench_) closeLink("the program closed");
}

QString HardwareController::benchName() const { return real_ ? real_->kind() + " " + real_->describe() : "virtual bench (in process)"; }

void HardwareController::updateUi()
{
    MainWindow& w = studio_.window();
    const MainWindow::Actions& a = w.actions();
    const bool tcpChosen = w.benchCombo()->currentIndex() == 1, serialChosen = w.benchCombo()->currentIndex() == 2;
    w.tcpForm()->setVisible(!serialChosen);  // the serial bench has no host, port or wire mode (ASCII only)
    w.serialForm()->setVisible(serialChosen);
    w.serialPortCombo()->setEnabled(!connected() && serialChosen);
    w.baudCombo()->setEnabled(!connected() && serialChosen);
    w.serialRefreshButton()->setEnabled(!connected() && serialChosen);
    if (serialChosen) w.wireCombo()->setCurrentIndex(0);
    a.connectHw->setEnabled(!connected());
    a.disconnectHw->setEnabled(connected());
    a.shadowRun->setEnabled(connected() && !running_);
    a.stopShadow->setEnabled(running_);
    w.benchCombo()->setEnabled(!connected());
    w.wireCombo()->setEnabled(!connected() && tcpChosen);
    w.hostEdit()->setEnabled(!connected() && tcpChosen);
    w.portSpin()->setEnabled(!connected() && tcpChosen);
    // a status the bridge latched is shown as the number it is (the bits are not interpreted yet)
    const unsigned status = real_ ? static_cast<unsigned>(real_->lastStatus()) : 0;
    QString text;
    if (!connected()) {
        text = "Bench: not connected";
    } else if (status != 0) {  // the hex value, then the names: as many as fit, else the first and "+N more"
        const QString head = QString("Bench: %1, status %2: ").arg(real_->shortName(), statusHex(status));
        const QFontMetrics fm(QApplication::font());
        const int room = 400 - fm.horizontalAdvance(head);  // the status bar label stays about this wide
        text = head + MainWindow::warningsText(statusNames(status), fm, room);
    } else {
        text = running_ ? "Bench: " + benchName() + ", shadow run active" : "Bench: " + benchName() + ", connected";
    }
    w.setBenchStatus(text);
    emit linkChanged();
}

bool HardwareController::connectBench()
{
    if (connected()) return true;
    MainWindow& w = studio_.window();
    QApplication::setOverrideCursor(Qt::WaitCursor);
    try {
        if (w.benchCombo()->currentIndex() == 1) {
            const auto mode = w.wireCombo()->currentIndex() == 0 ? aether::WireMode::Ascii : aether::WireMode::Json;
            auto t = std::make_unique<TcpBench>(w.hostEdit()->text().trimmed(), static_cast<quint16>(w.portSpin()->value()), mode);
            t->connect();
            QApplication::restoreOverrideCursor();
            return adopt(std::move(t));
        }
        if (w.benchCombo()->currentIndex() == 2) {
            const QString port = w.serialPortCombo()->currentData().toString();
            if (port.isEmpty()) throw ConnectionError("No serial port chosen. Plug in the adapter and press Refresh.");
            auto s = std::make_unique<SerialBench>(port, w.baudCombo()->currentData().toInt());
            s->connect();  // opens the port and waits for the bridge to answer a duty 0 command
            QApplication::restoreOverrideCursor();
            return adopt(std::move(s));
        }
        auto v = std::make_unique<aether::VirtualBench>();
        v->connect();
        real_ = nullptr;
        tcp_ = nullptr;
        bench_ = std::move(v);
    } catch (const std::exception& e) {
        QApplication::restoreOverrideCursor();
        studio_.log(DiagnosticViewer::Error, QString::fromUtf8(e.what()));
        updateUi();
        return false;
    }
    QApplication::restoreOverrideCursor();
    studio_.log(DiagnosticViewer::Info, "Bench connected: " + benchName());
    updateUi();
    return true;
}

bool HardwareController::adopt(std::unique_ptr<RealBench> bench)
{
    if (connected() || !bench) return false;
    real_ = bench.get();
    tcp_ = dynamic_cast<TcpBench*>(real_);
    bench_ = std::move(bench);
    haveLast_ = false;
    studio_.log(DiagnosticViewer::Info, "Bench connected: " + benchName());
    // After the handshake: duty 0 until the bridge is armed. A bridge that does not arm (a latched trip, a missing sensor) stays
    // connected, so that the monitor and the status bar show why; a shadow run tries to arm again and refuses to start.
    QString why;
    unsigned st = 0;
    try {
        const std::atomic<bool> never{false};
        if (!armBench(*bench_, settings_, never, &why, &st)) studio_.log(DiagnosticViewer::Warning, why);
        else studio_.log(DiagnosticViewer::Info, "Bench armed (status 0)");
    } catch (const std::exception& e) {
        studio_.log(DiagnosticViewer::Error, QString("Arming the bench: ") + e.what());
        closeLink("the bench stopped answering");
        updateUi();
        return false;
    }
    monitor_.start();
    updateUi();
    return true;
}

void HardwareController::setTestHooks(std::function<void(int)> armSleepMs, std::function<void(int)> paceSleepMs, bool keepAlive)
{
    settings_.armSleepMs = std::move(armSleepMs);
    settings_.paceSleepMs = std::move(paceSleepMs);
    settings_.keepAlive = keepAlive;
}

void HardwareController::refreshPorts()
{
    QComboBox* c = studio_.window().serialPortCombo();
    const QString wanted = c->currentData().toString();
    c->clear();
    bool found = false;
    for (const auto& p : serialPortList()) {
        c->addItem(p.second, p.first);
        found = found || p.first == wanted;
    }
    if (!wanted.isEmpty() && !found) c->addItem(wanted + " (not found)", wanted);  // a port asked for by name stays visible
    const int at = c->findData(wanted);
    if (at >= 0) c->setCurrentIndex(at);
}

QString HardwareController::selectBenchSpec(const QString& spec)
{
    MainWindow& w = studio_.window();
    const QStringList parts = spec.split(':');
    if (parts.value(0).toLower() == "serial" && parts.size() >= 2 && parts.size() <= 3 && !parts[1].isEmpty()) {
        bool ok = true;
        const int baud = parts.size() == 3 ? parts[2].toInt(&ok) : 115200;
        if (!ok || baud <= 0) return "bad baud rate in --bench " + spec;
        w.benchCombo()->setCurrentIndex(2);
        QComboBox* c = w.serialPortCombo();
        int at = c->findData(parts[1]);
        if (at < 0) {
            c->addItem(parts[1] + " (not found)", parts[1]);
            at = c->count() - 1;
        }
        c->setCurrentIndex(at);
        QComboBox* b = w.baudCombo();
        if (b->findData(baud) < 0) b->addItem(QString::number(baud), baud);
        b->setCurrentIndex(b->findData(baud));
        return {};
    }
    if (parts.value(0).toLower() == "tcp" && parts.size() == 3 && !parts[1].isEmpty()) {
        bool ok = false;
        const int port = parts[2].toInt(&ok);
        if (!ok || port < 1 || port > 65535) return "bad port in --bench " + spec;
        w.benchCombo()->setCurrentIndex(1);
        w.hostEdit()->setText(parts[1]);
        w.portSpin()->setValue(port);
        return {};
    }
    return "--bench must be serial:<port>[:<baud>] or tcp:<host>:<port>";
}

void HardwareController::showMonitor()
{
    if (studio_.currentNode() != "bench") return;
    if (haveLast_ ? static_cast<unsigned>(last_.status) != shownStatus_ : shownStatus_ != 0) {
        studio_.showNode("bench");  // the rows of the decoded status change
        return;
    }
    for (const Param& q : params())
        if (q.key.startsWith("live|")) studio_.window().inspector()->setValue(q.key, q.value, q.hasValue);
}

void HardwareController::pollMonitor()
{
    if (!real_ || running_) return;  // the worker thread owns the link during a run
    try {
        real_->command_duty(0.0, settings_.uBus);  // the monitor never asks for anything but duty 0
        last_ = real_->read_telemetry();
        haveLast_ = true;
    } catch (const std::exception& e) {
        studio_.log(DiagnosticViewer::Error, QString("Bench monitor: ") + e.what());
        closeLink("the bench stopped answering");
        updateUi();
        return;
    }
    showMonitor();
    updateUi();
}

void HardwareController::closeLink(const QString& why)
{
    if (bench_) {
        try {
            bench_->command_duty(0.0, settings_.uBus);  // throttle 0 while the link is still up
        } catch (const std::exception&) {
        }
        bench_->disconnect();  // the real benches command 0 once more, the virtual bench parks
    }
    studio_.log(DiagnosticViewer::Info, "Bench disconnected: " + why);
    monitor_.stop();
    haveLast_ = false;
    bench_.reset();
    real_ = nullptr;
    tcp_ = nullptr;
    showMonitor();
}

void HardwareController::disconnectBench()
{
    if (!connected()) return;
    stopAndJoin();
    closeLink("by the user");
    updateUi();
}

bool HardwareController::confirmSafety()
{
    if (safetyConfirmed_) return true;
    const QString host = tcp_ ? tcp_->host() : QString();  // a serial bench never skips the dialog
    if (skipForLoopback_ && (host == "127.0.0.1" || host == "localhost")) return true;
    QMessageBox box(QMessageBox::NoIcon, "Shadow Run on a " + real_->kind(),
                    "The motor will spin. Confirm every point before the first run:", QMessageBox::NoButton, &studio_.window());
    box.setTextFormat(Qt::PlainText);
    box.setInformativeText(kChecklist);
    box.addButton("Start the run", QMessageBox::AcceptRole);
    QPushButton* cancel = box.addButton(QMessageBox::Cancel);
    box.setDefaultButton(cancel);
    box.setEscapeButton(cancel);
    monitor_.stop();  // nothing is sent while the owner reads the checklist
    box.exec();
    if (connected()) monitor_.start();
    safetyConfirmed_ = box.clickedButton() != cancel && box.clickedButton() != nullptr;
    if (!safetyConfirmed_) studio_.log(DiagnosticViewer::Info, "Shadow run cancelled at the safety confirmation");
    return safetyConfirmed_;
}

bool HardwareController::startShadow()
{
    if (!connected() || running_) return false;
    if (real_ && !confirmSafety()) return false;
    stop_ = false;
    running_ = true;
    aether::BenchInterface* b = bench_.get();
    RealBench* real = real_;
    const ShadowSettings s = settings_;
    const QString name = benchName();
    thread_.reset(QThread::create([this, b, real, s, name] {
        const ShadowOutcome o = runShadow(*b, s, real != nullptr, stop_);  // a real bench is paced in real time
        if (real) real->moveTo(QCoreApplication::instance()->thread());  // the GUI thread gets the link back
        QMetaObject::invokeMethod(this, [this, o, name, real] { onFinished(o, name, real == nullptr); }, Qt::QueuedConnection);
    }));
    if (real) real->moveTo(thread_.get());
    thread_->start();
    studio_.log(DiagnosticViewer::Info, "Shadow run started on the " + name);
    updateUi();
    return true;
}

void HardwareController::stopShadow()
{
    if (running_) stop_ = true;
}

void HardwareController::stopAndJoin()
{
    if (!thread_) return;
    stop_ = true;
    thread_->wait();
    QCoreApplication::sendPostedEvents(this);  // the result of the run, if it is still queued
}

void HardwareController::onFinished(const ShadowOutcome& o, const QString& name, bool virtualBench)
{
    if (thread_) {
        thread_->wait();
        thread_.reset();
    }
    running_ = false;
    if (!o.error.isEmpty()) {
        studio_.log(DiagnosticViewer::Error, "Shadow run: " + o.reason + (o.benchStatus ? QString() : QString(". Throttle 0 was commanded where the link allowed it.")));
    } else {
        if (!o.t.isEmpty()) studio_.showStudy(shadowStudy(o, name, virtualBench));
        studio_.log(o.reason == "done" ? DiagnosticViewer::Info : DiagnosticViewer::Warning, "Shadow run ended: " + o.reason);
        if (!o.hint.isEmpty()) studio_.log(DiagnosticViewer::Warning, o.hint);
    }
    if (real_ && !real_->connected()) closeLink("the link was lost");
    updateUi();
    emit shadowFinished(o.stopped);
}

bool HardwareController::shadowOnVirtualBench()
{
    aether::VirtualBench bench;
    bench.connect();
    const std::atomic<bool> never{false};
    const ShadowOutcome o = runShadow(bench, settings_, false, never);
    bench.disconnect();
    if (!o.error.isEmpty()) {
        studio_.log(DiagnosticViewer::Error, "Shadow run: " + o.reason);
        return false;
    }
    return studio_.showStudy(shadowStudy(o, "virtual bench (in process)", true));
}

QVector<Param> HardwareController::params() const
{
    QVector<Param> out;
    for (const Knob& k : kKnobs) {
        Param p;
        p.key = QString("shd|") + k.key;
        p.label = k.label;
        p.unit = k.unit;
        p.group = "Shadow run options";
        p.value = settings_.*k.member;
        p.min = k.lo;
        p.max = k.hi;
        p.decimals = k.decimals;
        out.push_back(p);
    }
    // the bench monitor: what a real bench reports with duty 0 (sensors, no spinning)
    struct Mon {
        const char* key;
        const char* label;
        const char* unit;
        double v;
        int decimals;
        bool hex;
    };
    const Mon mon[] = {{"u_bus", "Bus voltage", "V", last_.u_bus, 2, false},   {"i_dc", "Bus current", "A", last_.i_dc, 3, false},
                       {"rpm", "Speed", "rpm", last_.rpm, 0, false},           {"temp_c", "Temperature", "degC", last_.temp_c, 1, false},
                       {"status", "Status word", "", static_cast<double>(last_.status), 0, true}};
    for (const Mon& m : mon) {
        Param p;
        p.key = QString("live|bench_") + m.key;
        p.label = m.label;
        p.unit = m.unit;
        p.group = "Bench monitor (duty 0)";
        p.value = haveLast_ ? m.v : 0;
        p.hasValue = haveLast_;
        p.hex = m.hex;
        p.min = -1e9;
        p.max = 1e9;
        p.decimals = m.decimals;
        p.readOnly = true;
        out.push_back(p);
    }
    // one row per bit of the status word, named (the value column is too narrow for the whole text)
    shownStatus_ = haveLast_ ? static_cast<unsigned>(last_.status) : 0;
    for (const QString& name : statusNames(shownStatus_)) {
        Param p;
        p.key = "live|bench_bit_" + name;
        p.label = name;
        p.group = "Bench status";
        p.text = "set";
        p.readOnly = true;
        out.push_back(p);
    }
    return out;
}

bool HardwareController::setParam(const QString& key, double value)
{
    if (running_) return false;
    for (const Knob& k : kKnobs)
        if (key == QString("shd|") + k.key) {
            settings_.*k.member = qBound(k.lo, value, k.hi);
            return true;
        }
    return false;
}

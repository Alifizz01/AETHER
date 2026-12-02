#include "hardwarecontroller.hpp"

#include "benchlink.hpp"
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
    connect(studio.window().benchCombo(), &QComboBox::currentIndexChanged, this, [this] { updateUi(); });
    updateUi();
}

HardwareController::~HardwareController() { stopAndJoin(); }

QString HardwareController::benchName() const { return tcp_ ? "TCP bench " + tcp_->describe() : "virtual bench (in process)"; }

void HardwareController::updateUi()
{
    MainWindow& w = studio_.window();
    const MainWindow::Actions& a = w.actions();
    const bool tcpChosen = w.benchCombo()->currentIndex() == 1;
    a.connectHw->setEnabled(!connected());
    a.disconnectHw->setEnabled(connected());
    a.shadowRun->setEnabled(connected() && !running_);
    a.stopShadow->setEnabled(running_);
    w.benchCombo()->setEnabled(!connected());
    w.wireCombo()->setEnabled(!connected() && tcpChosen);
    w.hostEdit()->setEnabled(!connected() && tcpChosen);
    w.portSpin()->setEnabled(!connected() && tcpChosen);
    w.setBenchStatus(!connected() ? "Bench: not connected" : running_ ? "Bench: " + benchName() + ", shadow run active" : "Bench: " + benchName() + ", connected");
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
            tcp_ = t.get();
            bench_ = std::move(t);
        } else {
            auto v = std::make_unique<aether::VirtualBench>();
            v->connect();
            tcp_ = nullptr;
            bench_ = std::move(v);
        }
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

void HardwareController::closeLink(const QString& why)
{
    if (bench_) {
        try {
            bench_->command_duty(0.0, settings_.uBus);  // throttle 0 while the link is still up
        } catch (const std::exception&) {
        }
        bench_->disconnect();  // the TCP bench commands 0 once more, the virtual bench parks
    }
    studio_.log(DiagnosticViewer::Info, "Bench disconnected: " + why);
    bench_.reset();
    tcp_ = nullptr;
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
    const QString host = tcp_ ? tcp_->host() : QString();
    if (skipForLoopback_ && (host == "127.0.0.1" || host == "localhost")) return true;
    QMessageBox box(QMessageBox::NoIcon, "Shadow Run on a TCP bench",
                    "The motor will spin. Confirm every point before the first run:", QMessageBox::NoButton, &studio_.window());
    box.setTextFormat(Qt::PlainText);
    box.setInformativeText(kChecklist);
    box.addButton("Start the run", QMessageBox::AcceptRole);
    QPushButton* cancel = box.addButton(QMessageBox::Cancel);
    box.setDefaultButton(cancel);
    box.setEscapeButton(cancel);
    box.exec();
    safetyConfirmed_ = box.clickedButton() != cancel && box.clickedButton() != nullptr;
    if (!safetyConfirmed_) studio_.log(DiagnosticViewer::Info, "Shadow run cancelled at the safety confirmation");
    return safetyConfirmed_;
}

bool HardwareController::startShadow()
{
    if (!connected() || running_) return false;
    if (tcp_ && !confirmSafety()) return false;
    stop_ = false;
    running_ = true;
    aether::BenchInterface* b = bench_.get();
    TcpBench* tcp = tcp_;
    const ShadowSettings s = settings_;
    const QString name = benchName();
    thread_.reset(QThread::create([this, b, tcp, s, name] {
        const ShadowOutcome o = runShadow(*b, s, tcp != nullptr, stop_);
        if (tcp) tcp->moveTo(QCoreApplication::instance()->thread());  // the GUI thread gets the socket back
        QMetaObject::invokeMethod(this, [this, o, name, tcp] { onFinished(o, name, tcp == nullptr); }, Qt::QueuedConnection);
    }));
    if (tcp) tcp->moveTo(thread_.get());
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
    if (!o.error.isEmpty())
        studio_.log(DiagnosticViewer::Error, "Shadow run: " + o.reason + ". Throttle 0 was commanded where the link allowed it.");
    else {
        if (!o.t.isEmpty()) studio_.showStudy(shadowStudy(o, name, virtualBench));
        studio_.log(o.reason == "done" ? DiagnosticViewer::Info : DiagnosticViewer::Warning, "Shadow run ended: " + o.reason);
    }
    if (tcp_ && !tcp_->connected()) closeLink("the link was lost");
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

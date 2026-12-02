#pragma once
#include "benchchannel.hpp"
#include "propertyinspector.hpp"
#include "shadowrun.hpp"

#include <QObject>
#include <QTimer>
#include <atomic>
#include <functional>
#include <memory>

class QThread;
class Studio;
class TcpBench;
class SerialBench;
namespace aether {
struct BenchInterface;
}

// The HARDWARE toolstrip tab: the bench link (virtual or TCP), the shadow run in a worker thread, and the
// shadow options shown in the Property Inspector under the Bench node.
//
// Threads: the GUI thread connects and disconnects. During a shadow run the bench (and the TCP socket)
// belong to the worker thread, the GUI only sets the stop flag. The result comes back as a queued call.
class HardwareController : public QObject {
    Q_OBJECT
public:
    explicit HardwareController(Studio& studio);
    ~HardwareController() override;

    bool connected() const { return bench_ != nullptr; }
    bool running() const { return running_; }
    aether::BenchInterface* bench() const { return bench_.get(); }
    TcpBench* tcp() const { return tcp_; }
    RealBench* real() const { return real_; }  // the TCP or serial bench, nullptr for the virtual one
    const ShadowSettings& settings() const { return settings_; }

    // Connect to what the toolstrip says: the virtual bench, the TCP host, port and wire mode, or the serial port and baud.
    bool connectBench();
    // Takes a bench that is already connected (the self-test hands in a serial bench over a fake bridge).
    bool adopt(std::unique_ptr<RealBench> bench);
    // `--bench serial:<port>[:<baud>]` or `tcp:<host>:<port>`: selects it in the toolstrip, no connect. Returns an
    // error text, empty when it worked.
    QString selectBenchSpec(const QString& spec);
    void refreshPorts();  // the serial port combo from the ports found now
    // Bench monitor: one poll with duty 0 (about 5 times per second while a real bench is connected and no run
    // is active). Never sends another duty than 0. A bench that stops answering closes the link.
    void pollMonitor();
    // Test hooks of the self-test (a simulated bridge with a simulated clock): waits of the arming loop and of the paced run,
    // and the keep-alive switch. The program never calls this.
    void setTestHooks(std::function<void(int)> armSleepMs, std::function<void(int)> paceSleepMs, bool keepAlive);
    QString lastBenchStatusText() const { return statusText_; }
    // Stops a running shadow run first, commands throttle 0 while the link is up, then closes it.
    void disconnectBench();
    // Needs a connected bench. A TCP bench asks for the safety confirmation first (once per session).
    bool startShadow();
    void stopShadow();  // sets the flag the wait callback checks, returns at once
    // Virtual bench, in this thread, no connection needed: for `--study shadow-run` and the self-test.
    bool shadowOnVirtualBench();

    // Inspector view of the shadow options. setParam refuses while a run is active.
    QVector<Param> params() const;
    bool setParam(const QString& key, double value);

    // INTERNAL, never reachable from the toolstrip, a dialog or the command line: lets the self-test skip the
    // safety dialog for a bench on 127.0.0.1. Any other host still asks.
    void skipSafetyDialogForLoopback(bool on) { skipForLoopback_ = on; }
    static const char* safetyText();

signals:
    void shadowFinished(bool stopped);
    void linkChanged();

private:
    void updateUi();
    void showMonitor();
    void onFinished(const ShadowOutcome& o, const QString& benchName, bool virtualBench);
    void stopAndJoin();
    bool confirmSafety();
    void closeLink(const QString& why);
    QString benchName() const;

    Studio& studio_;
    std::unique_ptr<aether::BenchInterface> bench_;
    RealBench* real_ = nullptr;  // bench_ when it is a TCP or serial bench
    TcpBench* tcp_ = nullptr;    // bench_ when it is a TCP bench
    QTimer monitor_;
    QString statusText_;     // decoded status of the last answer, "" when 0
    mutable unsigned shownStatus_ = 0;  // the status the Bench node was built with
    aether::Telemetry last_;
    bool haveLast_ = false;
    ShadowSettings settings_;
    std::unique_ptr<QThread> thread_;
    std::atomic<bool> stop_{false};
    bool running_ = false;
    bool safetyConfirmed_ = false;
    bool skipForLoopback_ = false;
};

// Self-test of the serial bench without hardware: the protocol logic runs over a fake bridge, a QIODevice that
// answers the way the firmware does (aether::serve_request on a VirtualBench, ASCII). Opening a real COM port, real
// baud rates and a real adapter being unplugged are NOT covered here.
#include "selftest.hpp"

#include "benchlink.hpp"
#include "hardwarecontroller.hpp"
#include "mainwindow.hpp"
#include "serialbench.hpp"
#include "shadowrun.hpp"
#include "studio.hpp"

#include "aether/emulator.hpp"
#include "aether/protocol.hpp"

#include <QComboBox>
#include <QElapsedTimer>
#include <QIODevice>
#include <QLineEdit>
#include <QSpinBox>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <QApplication>
#include <QThread>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <vector>

using selftest::check;

namespace {
// What the STM32 bridge looks like from the PC side. write() hands every request line to serve_request and queues the
// answer. Silent: never answers. vanishAfter: the n-th request is swallowed and the device is gone from then on.
class FakeBridge : public QIODevice {
public:
    aether::VirtualBench bench;
    bool silent = false;
    int vanishAfter = -1;
    int requests = 0, failedWrites = 0;
    std::vector<double> duties;  // duty of every request that arrived, in order

    FakeBridge() { bench.connect(); }
    bool isSequential() const override { return true; }
    qint64 bytesAvailable() const override { return out_.size() + QIODevice::bytesAvailable(); }
    bool waitForReadyRead(int msecs) override
    {
        if (gone_) {
            close();  // like a port whose adapter was pulled
            return false;
        }
        if (!out_.isEmpty()) return true;
        QThread::msleep(static_cast<unsigned long>(msecs));  // a silent bridge keeps the caller waiting for the whole time
        return false;
    }
    bool waitForBytesWritten(int) override
    {
        if (gone_) close();
        return !gone_;
    }

protected:
    qint64 readData(char* data, qint64 max) override
    {
        const qint64 n = std::min<qint64>(max, out_.size());
        std::memcpy(data, out_.constData(), static_cast<std::size_t>(n));
        out_.remove(0, static_cast<int>(n));
        return n;
    }
    qint64 writeData(const char* data, qint64 len) override
    {
        if (gone_) {
            ++failedWrites;
            return -1;
        }
        in_.append(data, static_cast<std::size_t>(len));
        for (const std::string& line : aether::extract_lines(in_)) {
            ++requests;
            duties.push_back(aether::decode_ascii_command(line + "\n").duty);
            if (vanishAfter >= 0 && requests >= vanishAfter) {
                gone_ = true;
                break;
            }
            if (silent) continue;
            const std::string reply = aether::serve_request(bench, line, aether::WireMode::Ascii);
            out_.append(reply.data(), static_cast<int>(reply.size()));
        }
        return len;
    }

private:
    std::string in_;
    QByteArray out_;
    bool gone_ = false;
};

// Records every duty that is asked of a bench, also the ones that cannot be delivered.
struct Spy : aether::BenchInterface {
    explicit Spy(aether::BenchInterface& b) : inner(b) {}
    aether::BenchInterface& inner;
    std::vector<double> asked;
    void connect() override { inner.connect(); }
    void disconnect() override { inner.disconnect(); }
    void command_duty(double d, double u) override
    {
        asked.push_back(d);
        inner.command_duty(d, u);
    }
    aether::Telemetry read_telemetry() override { return inner.read_telemetry(); }
};

struct Rig {
    FakeBridge* fake = new FakeBridge;
    std::unique_ptr<SerialBench> bench;
    explicit Rig(int timeoutMs = 300) : bench(new SerialBench(std::unique_ptr<QIODevice>(fake), "COM5", timeoutMs)) { fake->open(QIODevice::ReadWrite); }
};
}  // namespace

void runSerialTests(Studio& st)
{
    MainWindow& w = st.window();
    HardwareController* hw = st.hardware();
    hw->setTestHooks([](int) {}, {}, true);  // arming waits cost no wall time here: the fake bridge answers at once

    // 1 and 7: the toolstrip and the --bench option
    const bool entries = w.benchCombo()->count() == 3 && w.benchCombo()->itemText(2) == "Serial bench";
    w.benchCombo()->setCurrentIndex(2);
    bool bauds = w.baudCombo()->currentData().toInt() == 115200 && w.baudCombo()->findData(57600) >= 0 && w.baudCombo()->findData(230400) >= 0;
    check(entries && bauds && !w.serialForm()->isHidden() && w.tcpForm()->isHidden() && !w.wireCombo()->isEnabled() && w.wireCombo()->currentIndex() == 0 &&
              w.serialPortCombo()->isEnabled() && w.serialRefreshButton()->isEnabled(),
          "HARDWARE strip: third entry Serial bench shows Port, Refresh and Baud (115200 default), hides Host and Port, the wire is ASCII and not selectable");
    w.benchCombo()->setCurrentIndex(0);
    check(hw->selectBenchSpec("serial:COM5:230400").isEmpty() && w.benchCombo()->currentIndex() == 2 && w.serialPortCombo()->currentData().toString() == "COM5" &&
              w.baudCombo()->currentData().toInt() == 230400 && !hw->connected(),
          "--bench serial:COM5:230400 selects the serial bench, port and baud, and does not connect", w.serialPortCombo()->currentText());
    check(hw->selectBenchSpec("tcp:10.0.0.7:9000").isEmpty() && w.benchCombo()->currentIndex() == 1 && w.hostEdit()->text() == "10.0.0.7" && w.portSpin()->value() == 9000 &&
              !hw->selectBenchSpec("tcp:host").isEmpty() && !hw->selectBenchSpec("serial:").isEmpty() && !hw->selectBenchSpec("usb:1").isEmpty(),
          "--bench tcp:<host>:<port> selects the TCP bench, a malformed spec is refused with a message");
    w.benchCombo()->setCurrentIndex(0);
    w.portSpin()->setValue(8888);
    w.hostEdit()->setText("127.0.0.1");

    // 2: command_and_read over the shared channel equals the local virtual bench; the handshake sends duty 0 first
    {
        Rig r;
        r.bench->connect();
        aether::VirtualBench local;
        local.connect();
        bool equal = r.fake->requests == 1 && r.fake->duties[0] == 0.0;  // the handshake
        local.command_and_read(0.0, 24.0);  // the same first command on the local bench
        for (double d : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            const aether::Telemetry a = r.bench->command_and_read(d, 24.0), b = local.command_and_read(d, 24.0);
            // the ASCII frame rounds to 0.01 V, 0.001 A, 0.1 rpm, 0.1 degC
            equal = equal && std::abs(a.u_bus - b.u_bus) <= 0.005 + 1e-9 && std::abs(a.i_dc - b.i_dc) <= 0.0005 + 1e-9 && std::abs(a.rpm - b.rpm) <= 0.05 + 1e-9 &&
                    std::abs(a.temp_c - b.temp_c) <= 0.05 + 1e-9 && a.status == b.status;
        }
        check(equal && r.bench->connected(), "serial bench over a fake bridge: the handshake is one duty 0 command, command_and_read equals the local virtual bench (ASCII rounding)",
              QString("%1 requests").arg(r.fake->requests));

        // NaN and out of range duties are refused before anything is written
        const int before = r.fake->requests;
        bool refused = true;
        for (double d : {std::nan(""), -0.1, 1.5}) {
            try {
                r.bench->command_duty(d);
                refused = false;
            } catch (const aether::ProtocolError&) {
            }
        }
        check(refused && r.fake->requests == before && r.fake->failedWrites == 0, "serial bench: a NaN, negative or too large duty is refused before anything is written");

        // disconnect commands duty 0 while the link is up
        r.bench->command_duty(0.6);
        r.bench->disconnect();
        check(!r.fake->duties.empty() && r.fake->duties.back() == 0.0 && !r.bench->connected(), "serial bench: Disconnect commands throttle 0 before the port closes");
    }

    // 2 and 3: a silent bridge refuses the connection within the timeout and says what to check
    {
        Rig r(150);
        r.fake->silent = true;
        QElapsedTimer t;
        t.start();
        QString what;
        try {
            r.bench->connect();
        } catch (const aether::ConnectionError& e) {
            what = e.what();
        }
        check(what.contains("did not answer") && what.contains("wrong baud", Qt::CaseInsensitive) && what.contains("not powered") && t.elapsed() < 1000 && !r.bench->connected() && r.fake->requests == 1,
              "serial bench: a silent bridge is refused (bridge did not answer, wrong port, wrong baud, not powered) within the timeout", QString("%1 ms, %2").arg(t.elapsed()).arg(what));
    }

    // 3: the bridge latches a status: the status bar shows it as a hex number
    {
        Rig r;
        r.fake->bench.inject_fault("OPEN_CIRCUIT");
        r.bench->connect();
        hw->adopt(std::move(r.bench));
        hw->pollMonitor();
        const bool shown = w.benchStatusText().contains("status 0x") && w.benchStatusText().contains("COM5");
        const QString text = w.benchStatusText();
        hw->disconnectBench();
        check(shown, "status bar: a status the bridge latched is shown as a hex number (\"Bench: COM5, status 0x..\")", text);
    }

    // 4: the monitor polls with duty 0 only, shows the values in the Bench node, and does not run during a shadow run
    {
        Rig r;
        FakeBridge* fake = r.fake;
        r.bench->connect();
        hw->adopt(std::move(r.bench));  // arms: duty 0 frames
        const int base = fake->requests;
        w.selectNode("bench");
        for (int i = 0; i < 5; ++i) hw->pollMonitor();
        bool onlyZero = fake->requests == base + 5;
        for (double d : fake->duties) onlyZero = onlyZero && d == 0.0;
        bool rows = false;
        for (const Param& p : hw->params()) rows = rows || (p.key == "live|bench_u_bus" && p.hasValue && p.value > 1.0);
        check(onlyZero && rows, "bench monitor: 5 polls, every request is duty 0, the Bench node shows the bus voltage", QString("%1 requests").arg(fake->requests));
        hw->disconnectBench();
        bool cleared = true;
        for (const Param& p : hw->params()) cleared = cleared && (!p.key.startsWith("live|") || !p.hasValue);
        check(cleared && !hw->connected(), "bench monitor: after Disconnect the values are shown as --");
    }

    // 3: the safety checklist comes before the first shadow run on a serial bench too, Cancel sends nothing
    {
        Rig r;
        FakeBridge* fake = r.fake;
        r.bench->connect();
        hw->adopt(std::move(r.bench));
        const int base = fake->requests;
        bool shown = false, cancelDefault = false;
        QTimer::singleShot(300, [&] {
            auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            if (!box) return;
            shown = box->informativeText().contains("Motor clamped, no propeller, brake or fan load") && box->windowTitle().contains("serial bench");
            cancelDefault = box->defaultButton() == box->button(QMessageBox::Cancel);
            box->button(QMessageBox::Cancel)->click();
        });
        const bool started = hw->startShadow();
        check(!started && shown && cancelDefault && !hw->running() && fake->requests == base,
              "first shadow run on a serial bench: the safety checklist is asked, Cancel is the default and sends nothing",
              QString("%1 requests").arg(fake->requests));
        hw->disconnectBench();
    }

    // 3 and 5: the bridge vanishes in the middle of a shadow run: the run ends with a clear message and throttle 0 was asked
    {
        Rig r;
        FakeBridge* fake = r.fake;
        r.bench->connect();
        fake->vanishAfter = 8;
        Spy spy(*r.bench);
        const std::atomic<bool> never{false};
        ShadowSettings s;
        s.dt = 0.05;
        const ShadowOutcome o = runShadow(spy, s, false, never);
        check(!o.error.isEmpty() && o.error.contains("lost") && o.error.contains("COM5") && !spy.asked.empty() && spy.asked.back() == 0.0 && o.t.size() < 60 && !r.bench->connected(),
              "serial bench vanishes during a shadow run: the run ends with a message naming the lost link, throttle 0 was attempted",
              o.error + QString(", %1 rows, %2 asked, %3 requests").arg(o.t.size()).arg(spy.asked.size()).arg(fake->requests));
    }
}

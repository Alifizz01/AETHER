// Self-test against the firmware's own logic: the C core of firmware/bench_bridge (aether_bridge_core) runs in this process behind
// a QIODevice, fed with the bytes the app writes, ticked every 10 ms of SIMULATED time, and its answers are read back by the
// real SerialBench / BenchChannel / runShadow code. The motor behind it is an aether::VirtualBench (noise off) driven by the
// bridge's applied throttle.
//
// Clocks. The bridge has no clock of its own: SimBridge::advance(ms) is the only thing that moves its time (10 ms per tick).
// The app code reaches it in three places, all driven by the simulation instead of the wall clock:
//   1. a wait for an answer (BenchChannel -> waitForReadyRead): SimBridge::waitForReadyRead advances the bridge in 10 ms steps
//      until an answer is queued, or the timeout of the channel (300 ms) has passed in simulated time;
//   2. the arming loop and the paced waits of a run: ShadowSettings::armSleepMs / paceSleepMs call advance(ms) (the pace hook
//      adds 16 ms, the overshoot of a Windows sleep, so that a run WITHOUT keep-alive really misses the 500 ms timeout);
//   3. the monitor: the test calls HardwareController::pollMonitor() itself and advances 190 ms between the polls.
// Nothing sleeps, so the whole file runs in well under a second of wall time.
#include "selftest.hpp"

#include "benchlink.hpp"
#include "benchstatus.hpp"
#include "hardwarecontroller.hpp"
#include "mainwindow.hpp"
#include "propertyinspector.hpp"
#include "serialbench.hpp"
#include "shadowrun.hpp"
#include "studio.hpp"
#include "studytab.hpp"

#include "bridge_core.h"

#include "aether/emulator.hpp"
#include "aether/wire.hpp"

#include <QElapsedTimer>
#include <QIODevice>
#include <QTabWidget>
#include <algorithm>
#include <cstring>
#include <memory>
#include <vector>

using selftest::check;

namespace {
struct Arrival {
    uint32_t t;        // ms of simulated time
    double duty;       // duty of the command that arrived
    double outBefore;  // the bridge's applied throttle when it arrived
};

// The bridge as the PC sees it. The records live in a shared block, because the SerialBench that owns the device may be gone
// (Disconnect) when the test looks at them.
struct SimLog {
    std::vector<double> duties;  // duty of every valid command, in order
    std::vector<Arrival> arrivals;
    unsigned statusSeen = 0;     // every status bit any answer carried
    aether::Telemetry last;      // the last answer, parsed
    double maxOut = 0.0;
    int tripAtMs = -1, zeroAfterTripMs = -1;
};

class SimBridge : public QIODevice {
public:
    br_bridge b;
    aether::VirtualBench bench;
    std::shared_ptr<SimLog> log = std::make_shared<SimLog>();
    uint32_t now = 0;
    double extraCurrent = 0.0;   // A added to the measured current: a fault on the power sensor line
    bool tempDelivered = true;   // false: the DS18B20 stops delivering

    SimBridge() : bench(quiet())
    {
        br_bridge_init(&b, 0, 16.0);
        bench.connect();
    }
    static aether::VirtualBenchParams quiet()
    {
        aether::VirtualBenchParams p;
        p.noise_i_dc_std = p.noise_rpm_std = p.noise_v_std = p.noise_temp_std = 0.0;
        return p;
    }

    // Simulated time moves in 10 ms ticks; the remainder of a call is carried over to the next one.
    void advance(int ms)
    {
        carry_ += ms;
        for (; carry_ >= 10; carry_ -= 10) tick();
    }

    bool isSequential() const override { return true; }
    qint64 bytesAvailable() const override { return out_.size() + QIODevice::bytesAvailable(); }
    bool waitForReadyRead(int msecs) override
    {
        for (int t = 0; t < msecs && out_.isEmpty(); t += 10) advance(10);
        return !out_.isEmpty();
    }
    bool waitForBytesWritten(int) override { return true; }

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
        for (qint64 i = 0; i < len; ++i) {
            const double outBefore = b.sup.out;
            if (br_bridge_feed(&b, static_cast<uint8_t>(data[i]), now)) {
                log->duties.push_back(b.cmd.duty);
                log->arrivals.push_back({now, b.cmd.duty, outBefore});
            }
        }
        return len;
    }

private:
    void tick()
    {
        now += 10;
        ++ticks_;
        bench.command_duty(b.sup.out, 12.0);  // the motor gets what the bridge applies, on a 3S supply
        const aether::Telemetry t = bench.read_telemetry();
        br_inputs in{};
        in.ina_ok = 1;
        in.u_bus_v = t.u_bus;
        in.i_dc_a = t.i_dc + extraCurrent;
        in.temp_new = tempDelivered && ticks_ % 100 == 1;  // a DS18B20 reading about once a second
        in.temp_c = t.temp_c;
        in.rpm = t.rpm;
        br_bridge_tick(&b, now, &in);
        log->maxOut = std::max(log->maxOut, b.sup.out);
        if (b.sup.state == BR_TRIPPED && log->tripAtMs < 0 && b.sup.out > 0.0) log->tripAtMs = static_cast<int>(now);
        if (log->tripAtMs >= 0 && log->zeroAfterTripMs < 0 && b.sup.out == 0.0) log->zeroAfterTripMs = static_cast<int>(now);
        char buf[BR_TLM_MAX];
        for (size_t n; (n = br_bridge_reply(&b, buf, sizeof buf)) > 0;) {
            out_.append(buf, static_cast<int>(n));
            log->last = aether::parse_telemetry_frame(aether::WireMode::Ascii, std::string(buf, n - 1));
            log->statusSeen |= static_cast<unsigned>(log->last.status);
        }
    }

    QByteArray out_;
    long ticks_ = 0;
    int carry_ = 0;
};

struct SimRig {
    SimBridge* sim = new SimBridge;
    std::unique_ptr<SerialBench> bench;
    SimRig() : bench(new SerialBench(std::unique_ptr<QIODevice>(sim), "COM5", 300)) { sim->open(QIODevice::ReadWrite); }
    ShadowSettings settings(int paceJitterMs = 16) const
    {
        ShadowSettings s;  // default tick 0.5 s, ceiling 0.25
        SimBridge* p = sim;
        s.armSleepMs = [p](int ms) { p->advance(ms); };
        s.paceSleepMs = [p, paceJitterMs](int ms) { p->advance(ms + paceJitterMs); };
        return s;
    }
};

// A bench that answers a fixed telemetry: for the status bar texts.
struct StubBench : RealBench {
    unsigned status;
    explicit StubBench(unsigned s) : status(s) {}
    void connect() override {}
    void disconnect() override {}
    void command_duty(double, double) override {}
    aether::Telemetry read_telemetry() override
    {
        aether::Telemetry t;
        t.u_bus = 12.0;
        t.status = static_cast<int>(status);
        return t;
    }
    bool connected() const override { return true; }
    QString describe() const override { return "stub"; }
    QString shortName() const override { return "stub"; }
    QString kind() const override { return "serial bench"; }
    int lastStatus() const override { return static_cast<int>(status); }
    void moveTo(QThread*) override {}
};

StudyTab* shadowTab(Studio& st)
{
    QTabWidget* tabs = st.window().centreTabs();
    for (int i = 1; i < tabs->count(); ++i)
        if (tabs->tabText(i) == "Shadow Run") return qobject_cast<StudyTab*>(tabs->widget(i));
    return nullptr;
}

void noHooks(HardwareController* hw) { hw->setTestHooks([](int) {}, {}, true); }
}  // namespace

void runBridgeTests(Studio& st)
{
    HardwareController* hw = st.hardware();
    MainWindow& w = st.window();
    const std::atomic<bool> never{false};

    // the table of the app is the table of the header
    {
        const unsigned want[11] = {BR_ST_OVERCURRENT, BR_ST_OVERVOLTAGE, BR_ST_UNDERVOLTAGE, BR_ST_OVERTEMP, BR_ST_SENSOR_POWER, BR_ST_SENSOR_TEMP,
                                   BR_ST_OVERSPEED,   BR_ST_LINK_TIMEOUT, BR_ST_NOT_ARMED,    BR_ST_WDG_RESET, BR_ST_DUTY_LIMITED};
        bool same = true;
        for (int i = 0; i < 11; ++i) same = same && kStatusBits[i].value == want[i];
        check(same && statusText(0x108) == "over-temperature, not armed", "status table: the 11 values equal the BR_ST_* defines of bridge_core.h, 0x108 decodes to \"over-temperature, not armed\"",
              statusText(0x108));
    }

    // a. connect: handshake, then armed, the status bar shows no status
    {
        SimRig r;
        SimBridge* sim = r.sim;
        std::shared_ptr<SimLog> log = sim->log;
        const ShadowSettings s = r.settings();
        hw->setTestHooks(s.armSleepMs, s.paceSleepMs, true);
        r.bench->connect();
        const bool handshakeZero = log->duties.size() == 1 && log->duties[0] == 0.0;
        hw->adopt(std::move(r.bench));
        bool allZero = true;
        for (double d : log->duties) allZero = allZero && d == 0.0;
        check(handshakeZero && hw->connected() && sim->b.sup.state == BR_RUNNING && sim->b.sup.status == 0 && allZero && log->statusSeen == 0 &&
                  w.benchStatusText().contains("serial bench COM5") && !w.benchStatusText().contains("status"),
              "real bridge logic: connect = handshake with duty 0, then armed (RUNNING, status 0) after the hold time, the status bar shows the bench without a status",
              QString("%1 duty 0 commands, %2 ms simulated, \"%3\"").arg(log->duties.size()).arg(sim->now).arg(w.benchStatusText()));

        // i. the monitor
        const int n0 = static_cast<int>(log->duties.size());
        bool stayed = true;
        for (int i = 0; i < 15; ++i) {  // 3 s of simulated time at 200 ms
            hw->pollMonitor();
            sim->advance(190);
            stayed = stayed && sim->b.sup.state == BR_RUNNING && sim->b.sup.status == 0;
        }
        bool zeros = static_cast<int>(log->duties.size()) > n0;
        for (double d : log->duties) zeros = zeros && d == 0.0;
        double uShown = -1, iShown = -1, rpmShown = -1;
        for (const Param& p : hw->params()) {
            if (p.key == "live|bench_u_bus") uShown = p.value;
            if (p.key == "live|bench_i_dc") iShown = p.value;
            if (p.key == "live|bench_rpm") rpmShown = p.value;
        }
        check(zeros && stayed && uShown == log->last.u_bus && iShown == log->last.i_dc && rpmShown == log->last.rpm && log->statusSeen == 0,
              "real bridge logic, bench monitor: only duty 0 reaches the bridge, it stays armed across 3 s of simulated time, the live values equal what the bridge reported",
              QString("%1 commands, U %2 V, I %3 A, simulated %4 ms").arg(log->duties.size() - n0).arg(uShown).arg(iShown).arg(sim->now));

        // h. Disconnect with the link up: the last command that reached the bridge is duty 0
        hw->bench()->command_duty(0.2);
        hw->disconnectBench();
        check(!hw->connected() && !log->duties.empty() && log->duties.back() == 0.0, "real bridge logic: Disconnect with a throttle commanded, the last command the bridge received has duty 0");
        noHooks(hw);
    }

    // h. window close: the controller is destroyed with the link up
    {
        SimRig r;
        std::shared_ptr<SimLog> log = r.sim->log;
        const ShadowSettings s = r.settings();
        auto* hc2 = new HardwareController(st);
        hc2->setTestHooks(s.armSleepMs, s.paceSleepMs, true);
        r.bench->connect();
        hc2->adopt(std::move(r.bench));
        hc2->bench()->command_duty(0.2);
        const double before = log->duties.back();
        delete hc2;
        check(before == 0.2 && log->duties.back() == 0.0, "real bridge logic: closing the program with the link up commands throttle 0 first", QString("last before %1, after %2").arg(before).arg(log->duties.back()));
    }

    // b. a paced run with the default 0.5 s tick, keep-alive on
    {
        SimRig r;
        r.bench->connect();
        const ShadowSettings s = r.settings();
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        const SimLog& log = *r.sim->log;
        // compare: after at least 300 ms of the same command the applied throttle is within 0.011 of it (the bridge rises 0.005 per
        // 10 ms, so a step of up to 0.0714 is done in 150 ms); and it never goes above the highest command seen
        int compared = 0;
        bool follows = true;
        double maxCmd = 0.0;
        for (std::size_t i = 0; i < log.arrivals.size(); ++i) {
            maxCmd = std::max(maxCmd, log.arrivals[i].duty);
            if (i < 3) continue;
            const double d = log.arrivals[i].duty;
            if (log.arrivals[i - 1].duty == d && log.arrivals[i - 2].duty == d && log.arrivals[i - 3].duty == d) {
                ++compared;
                follows = follows && std::abs(log.arrivals[i].outBefore - d) <= 0.011;
            }
        }
        check(o.error.isEmpty() && o.reason == "done" && o.t.size() == 60 && !o.bridgeStop && !(log.statusSeen & BR_ST_LINK_TIMEOUT) && !(log.statusSeen & BR_ST_DUTY_LIMITED) &&
                  follows && compared > 300 && log.maxOut <= maxCmd + 1e-9 && std::abs(maxCmd - 0.25) < 1e-9,
              "real bridge logic: a paced shadow run with the default 0.5 s tick completes with keep-alive, no LINK_TIMEOUT, the applied throttle follows the scaled profile (peak 0.25)",
              QString("%1 rows, %2 commands, %3 compared, bridge output peak %4").arg(o.t.size()).arg(log.arrivals.size()).arg(compared).arg(log.maxOut, 0, 'f', 3));
    }

    // c. the same run without keep-alive: the bridge disarms
    {
        SimRig r;
        r.bench->connect();
        ShadowSettings s = r.settings();
        s.keepAlive = false;
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        check(o.bridgeStop && o.statusNames.contains("link timeout") && (r.sim->log->statusSeen & BR_ST_LINK_TIMEOUT) && o.reason.contains("link timeout") && o.t.size() < 60,
              "real bridge logic: the same run without keep-alive ends with LINK_TIMEOUT decoded in the message (check b can fail)", o.reason);
    }

    // d. the throttle ceiling
    {
        SimRig r;
        r.bench->connect();
        ShadowSettings s = r.settings();
        s.ceiling = 0.60;
        r.sim->b.cfg.duty_max = 0.30;  // the bridge's own maximum is lower than the ceiling
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        check(o.bridgeStop && o.statusNames.contains("duty limited") && o.hint.contains("duty_max") && o.hint.contains("lower than the throttle ceiling") && o.t.size() < 60,
              "real bridge logic: ceiling 0.60 against duty_max 0.30 stops the run at DUTY_LIMITED and the message names the bridge's limit (ceiling 0.25 ran without it, check b)",
              o.reason + " | " + o.hint.left(70));
    }

    // e. over-current trip during a run, then refusal until the cause is gone
    {
        SimRig r;
        SimBridge* sim = r.sim;
        r.bench->connect();
        ShadowSettings s = r.settings();
        sim->b.cfg.i_max_a = 0.5;  // below what the simulated motor draws at the peak of the profile
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        sim->advance(100);
        const SimLog& log = *sim->log;
        const bool tripped = o.bridgeStop && o.statusNames.contains("over-current") && o.reason.contains("over-current") && log.tripAtMs >= 0;
        const bool ramp = log.zeroAfterTripMs >= 0 && log.zeroAfterTripMs - log.tripAtMs <= 70 && sim->b.sup.out == 0.0;
        check(tripped && ramp, "real bridge logic: an over-current trips the bridge during a run, the run stops with \"over-current\", the output reaches 0 within its trip ramp",
              QString("%1, ramp %2 ms").arg(o.reason).arg(log.zeroAfterTripMs - log.tripAtMs));

        sim->extraCurrent = 9.0;  // the cause is still there
        const ShadowOutcome refused = runShadow(*r.bench, s, true, never);
        const bool noStart = !refused.error.isEmpty() && refused.error.contains("did not arm") && refused.error.contains("over-current") && refused.t.empty();
        sim->extraCurrent = 0.0;
        sim->b.cfg.i_max_a = 4.0;  // the cause is gone
        const ShadowOutcome again = runShadow(*r.bench, s, true, never);
        check(noStart && again.error.isEmpty() && again.reason == "done" && !again.t.empty(),
              "real bridge logic: after the trip a new run is refused while the cause is there, and starts again once arming succeeds after the cause is gone", refused.error.left(80));
    }

    // f. the temperature sensor stops delivering
    {
        SimRig r;
        SimBridge* sim = r.sim;
        r.bench->connect();
        ShadowSettings s = r.settings();
        int calls = 0;
        s.paceSleepMs = [sim, &calls](int ms) {
            if (++calls == 20) sim->tempDelivered = false;  // about 2 s into the run: the reading goes stale after 3 s more
            sim->advance(ms + 16);
        };
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        check(o.bridgeStop && o.statusNames.contains("temperature sensor failed") && (sim->log->statusSeen & BR_ST_SENSOR_TEMP) && o.t.size() < 60,
              "real bridge logic: a temperature sensor that stops delivering trips the bridge, the run stops with \"temperature sensor failed\"", o.reason);
    }

    // g. Stop in the middle of a run
    {
        SimRig r;
        SimBridge* sim = r.sim;
        r.bench->connect();
        ShadowSettings s = r.settings();
        std::atomic<bool> stop{false};
        int calls = 0;
        s.paceSleepMs = [sim, &calls, &stop](int ms) {
            if (++calls == 12) stop = true;
            sim->advance(ms + 16);
        };
        const ShadowOutcome o = runShadow(*r.bench, s, true, stop);
        const double outAtStop = sim->b.sup.out;
        sim->advance(400);
        const bool shown = st.showStudy(shadowStudy(o, "serial bench COM5", false));
        StudyTab* tab = shadowTab(st);
        const int rows = tab ? tab->result().plots.value(0).series.value(0).x.size() : 0;
        check(o.stopped && !o.t.empty() && o.t.size() < 60 && sim->b.sup.out == 0.0 && outAtStop > 0.0 && shown && rows == o.t.size() && tab->result().note.startsWith("Run stopped by the user"),
              "real bridge logic: Stop during a run, the bridge's output ramps to 0 and the partial rows are shown in the Shadow Run tab",
              QString("%1 rows, output %2 at the end of the run, 0 400 ms later").arg(o.t.size()).arg(outAtStop, 0, 'f', 3));
        if (tab && tab->result().note.contains("peak throttle of 0.25"))
            check(true, "Shadow Run tab of a real bench states the scaling: \"" + tab->result().note.section('\n', 1, 1).right(60) + "\"");
        else
            check(false, "Shadow Run tab of a real bench states the scaling", tab ? tab->result().note : QString("no tab"));
    }

    // j. a status with a bit the table does not know
    {
        hw->setTestHooks([](int) {}, {}, true);
        const bool names = statusText(0x808) == "over-temperature, bit 11" && statusText(0x7FF).split(", ").size() == 11;
        hw->adopt(std::unique_ptr<RealBench>(new StubBench(0x808)));
        const QString text = w.benchStatusText();
        hw->disconnectBench();
        hw->adopt(std::unique_ptr<RealBench>(new StubBench(0x7FF)));
        const QString crowded = w.benchStatusText();
        hw->disconnectBench();
        check(names && text == "Bench: stub, status 0x808: over-temperature, bit 11" && crowded.startsWith("Bench: stub, status 0x7FF: over-current") && crowded.contains("+10 more"),
              "real bridge logic: a status with an unknown bit shows \"bit 11\", a long list is cut to the first name and \"+N more\"", text + " | " + crowded);
    }
}

// Self-test against the firmware's own logic: the C core of firmware/bench_bridge (aether_bridge_core) runs in this process behind
// a QIODevice, fed with the bytes the app writes, ticked every 10 ms of SIMULATED time, and its answers are read back by the
// real SerialBench / BenchChannel / runShadow / jog code. The motor behind it is an aether::VirtualBench (noise off) driven by the
// bridge's applied throttle. Both profiles of the firmware run: the ESC profile (INA226 values, DS18B20) and the DC motor profile.
//
// What feeds the DC profile (a STAND-IN for a motor, not a model of the owner's small brushed motor): the bridge's ADC sums are
// built from the same VirtualBench telemetry, with the bridge's own conversion knobs inverted (b.cfg):
//   bus voltage   counts = (U_bus / bus_divider + bus_offset_v) / vref_v * 4095
//   current       counts = (I_dc * shunt_ohm + i_offset_v) / vref_v * 4095
//   motor voltage counts = ((k_e * omega - emf_offset_v) / emf_divider) / vref_v * 4095, omega = rpm * 2 pi / 60 of the VirtualBench,
//                 k_e = 0.0104 V s/rad, the VirtualBench's own constant
// every value rounded to a whole count and repeated for 40 samples per tick. The VirtualBench runs on 5 V (12 V for the ESC profile).
// The speed comes from the firmware's default method, the coast window (BR_EMF_WINDOW): when the core asked for a window in a tick
// (b.win_request), the next tick delivers its result as br_adc_raw.win_done = 1, win_n = 4 conversions, win_sum1 and win_sum2 = the
// terminal counts of the half-window and the end-of-window sample, each the terminal stand-in above times win_n. The stand-in has
// no motor inductance, so both samples are the same count; the test that makes them disagree adds windowDisagreeV to the second one.
// BR_EMF_IN_PWM is fed too (n_off, sum_emf: the same terminal count) for the one check on that alternative method.
// So the numbers a DC test sees are those of a brushless motor model on a 5 V supply: they exercise the code paths (conversions,
// limits, arming, the "no sensor" temperature, the speed that is exactly 0 without a valid estimate), they say nothing about the real
// motor. The 2 % of duty the window costs on the real board is not simulated: the stand-in motor gets the commanded duty.
//
// Clocks. The bridge has no clock of its own: SimBridge::advance(ms) is the only thing that moves its time (10 ms per tick).
// The app code reaches it in these places, all driven by the simulation instead of the wall clock:
//   1. a wait for an answer (BenchChannel -> waitForReadyRead): SimBridge::waitForReadyRead advances the bridge in 10 ms steps
//      until an answer is queued, or the timeout of the channel (300 ms) has passed in simulated time;
//   2. the arming loop and the paced waits of a run: ShadowSettings::armSleepMs / paceSleepMs call advance(ms) (the pace hook
//      adds 16 ms, the overshoot of a Windows sleep, so that a run WITHOUT keep-alive really misses the 500 ms timeout);
//   3. the monitor and the jog: the test calls HardwareController::pollMonitor() / jogTick() itself and advances the rest of the
//      100 ms between the calls.
// Nothing sleeps, so the whole file runs in about a second of wall time.
#include "selftest.hpp"

#include "benchlink.hpp"
#include "benchstatus.hpp"
#include "hardwarecontroller.hpp"
#include "jogbutton.hpp"
#include "mainwindow.hpp"
#include "propertyinspector.hpp"
#include "serialbench.hpp"
#include "shadowrun.hpp"
#include "studio.hpp"
#include "studytab.hpp"

#include "bridge_core.h"

#include "aether/emulator.hpp"
#include "aether/wire.hpp"

#include <QApplication>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFocusEvent>
#include <QIODevice>
#include <QKeyEvent>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPushButton>
#include <QTabWidget>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

using selftest::check;

namespace {
constexpr double kPi = 3.14159265358979323846;

struct Arrival {
    uint32_t t;        // ms of simulated time
    double duty;       // duty of the command that arrived
    double outBefore;  // the bridge's applied throttle when it arrived
};

// The records live in a shared block, because the SerialBench that owns the device may be gone (Disconnect) when the test looks.
struct SimLog {
    std::vector<double> duties;  // duty of every valid command, in order
    std::vector<Arrival> arrivals;
    unsigned statusSeen = 0;     // every status bit any answer carried
    aether::Telemetry last;      // the last answer, parsed
    double maxOut = 0.0, maxI = 0.0;
    int tripAtMs = -1, zeroAfterTripMs = -1;
};

class SimBridge : public QIODevice {
public:
    br_bridge b;
    aether::VirtualBench bench;
    std::shared_ptr<SimLog> log = std::make_shared<SimLog>();
    int profile;
    uint32_t now = 0;
    double extraCurrent = 0.0;   // A added to the measured current: a fault on the power sensor line
    bool tempDelivered = true;   // ESC profile: false = the DS18B20 stops delivering
    double windowDisagreeV = 0.0;  // DC profile: V added to the second sample of a window (the motor current had not decayed)

    explicit SimBridge(int p) : bench(quiet()), profile(p)
    {
        br_bridge_init_profile(&b, 0, 16.0, p);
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
        bench.command_duty(b.sup.out, profile == BR_PROFILE_DCMOTOR ? 5.0 : 12.0);  // the motor gets what the bridge applies
        const aether::Telemetry t = bench.read_telemetry();
        const double current = t.i_dc + extraCurrent;
        log->maxI = std::max(log->maxI, std::abs(current));
        if (profile == BR_PROFILE_DCMOTOR) {
            const br_config& c = b.cfg;
            auto counts = [&c](double adcVolts) { return std::round(std::clamp(adcVolts / c.vref_v * BR_ADC_FULL_SCALE, 0.0, BR_ADC_FULL_SCALE)); };
            const double omega = t.rpm * 2.0 * kPi / 60.0;
            const double terminal = 0.0104 * omega;  // stand-in for the back-EMF, see the header comment
            br_adc_raw raw{};
            raw.n_on = raw.n_off = 40;
            raw.sum_bus = static_cast<uint32_t>(counts(t.u_bus / c.bus_divider + c.bus_offset_v)) * 40u;
            raw.sum_cur = static_cast<uint32_t>(counts(current * c.shunt_ohm + c.i_offset_v)) * 40u;
            raw.sum_emf = static_cast<uint32_t>(counts((terminal - c.emf_offset_v) / c.emf_divider)) * 40u;
            if (windowRequested_) {  // the window the core asked for in the last tick has ended
                raw.win_done = 1;
                raw.win_n = 4;
                raw.win_sum1 = static_cast<uint32_t>(counts((terminal - c.emf_offset_v) / c.emf_divider)) * raw.win_n;
                raw.win_sum2 = static_cast<uint32_t>(counts((terminal + windowDisagreeV - c.emf_offset_v) / c.emf_divider)) * raw.win_n;
            }
            br_bridge_tick_dc(&b, now, &raw, 0.0);
            windowRequested_ = b.win_request != 0;
        } else {
            br_inputs in{};
            in.ina_ok = 1;
            in.u_bus_v = t.u_bus;
            in.i_dc_a = current;
            in.temp_new = tempDelivered && ticks_ % 100 == 1;  // a DS18B20 reading about once a second
            in.temp_c = t.temp_c;
            in.rpm = t.rpm;
            br_bridge_tick(&b, now, &in);
        }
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
    bool windowRequested_ = false;
    long ticks_ = 0;
    int carry_ = 0;
};

struct SimRig {
    SimBridge* sim;
    std::unique_ptr<SerialBench> bench;
    explicit SimRig(int profile, double iMax = 0.0) : sim(new SimBridge(profile)), bench(new SerialBench(std::unique_ptr<QIODevice>(sim), "COM5", 300))
    {
        sim->open(QIODevice::ReadWrite);
        if (iMax > 0.0) sim->b.cfg.i_max_a = iMax;
    }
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

// The largest current the healthy simulated motor draws over a whole shadow run of this profile.
double peakCurrent(int profile)
{
    SimRig r(profile, 1e9);
    r.bench->connect();
    const std::atomic<bool> never{false};
    runShadow(*r.bench, r.settings(), true, never);
    return r.sim->log->maxI;
}

// a Qt dialog button: the first press of the session asks the safety checklist, the self-test confirms it
void confirmChecklistLater(std::shared_ptr<bool> shown)
{
    QTimer::singleShot(300, [shown] {
        auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        if (!box) return;
        *shown = true;
        for (QAbstractButton* b : box->buttons())
            if (b->text() == "Start the run") b->click();
    });
}

// One real-bridge scenario set for one profile.
void runProfile(Studio& st, int profile, bool askedChecklistBefore)
{
    HardwareController* hw = st.hardware();
    MainWindow& w = st.window();
    const bool dc = profile == BR_PROFILE_DCMOTOR;
    const QString tag = dc ? "DC profile" : "ESC profile";
    auto name = [&tag](const QString& s) { return "real bridge logic, " + tag + ": " + s; };
    const std::atomic<bool> never{false};
    const double peak = peakCurrent(profile);
    br_config defaults;  // the firmware's own default current limit of this profile
    if (dc) br_config_default_dcmotor(&defaults);
    else br_config_default(&defaults);
    const double iHealthy = std::max(defaults.i_max_a, 2.0 * peak);  // a healthy bench must not trip on its own current
    const double iTrip = 0.5 * peak;
    auto rig = [&] { return SimRig(profile, iHealthy); };

    // a. connect, arm; i. the monitor
    {
        SimRig r = rig();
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
              name("connect = handshake with duty 0, then armed (RUNNING, status 0) after the hold time, the status bar shows the bench without a status"),
              QString("%1 duty 0 commands, %2 ms simulated").arg(log->duties.size()).arg(sim->now));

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
        bool tempHas = true, speedLabel = false;
        for (const Param& p : hw->params()) {
            if (p.key == "live|bench_u_bus") uShown = p.value;
            if (p.key == "live|bench_i_dc") iShown = p.value;
            if (p.key == "live|bench_rpm") {
                rpmShown = p.value;
                speedLabel = p.label == "Speed (bridge estimate or sensor)";
            }
            if (p.key == "live|bench_temp_c") tempHas = p.hasValue;
        }
        check(zeros && stayed && uShown == log->last.u_bus && iShown == log->last.i_dc && rpmShown == log->last.rpm && log->statusSeen == 0,
              name("bench monitor: only duty 0 reaches the bridge, it stays armed across 3 s of simulated time, the live values equal what the bridge reported"),
              QString("%1 commands, U %2 V, I %3 A, simulated %4 ms").arg(log->duties.size() - n0).arg(uShown).arg(iShown).arg(sim->now));
        // items 1 and 2 on the monitor: no sensor shows "--", the speed row carries the new label
        check(speedLabel && (dc ? !tempHas && log->last.temp_c == BR_TEMP_NONE_C : tempHas),
              name(dc ? "monitor: the temperature of a bench without a sensor (BR_TEMP_NONE_C) shows \"--\", the speed row reads \"Speed (bridge estimate or sensor)\""
                      : "monitor: the temperature is a reading, the speed row reads \"Speed (bridge estimate or sensor)\""),
              QString("TEMP_C on the wire %1").arg(log->last.temp_c));

        // h. Disconnect with the link up
        hw->bench()->command_duty(0.2);
        hw->disconnectBench();
        check(!hw->connected() && !log->duties.empty() && log->duties.back() == 0.0, name("Disconnect with a throttle commanded, the last command the bridge received has duty 0"));
        noHooks(hw);
    }

    // h. window close: the controller is destroyed with the link up
    {
        SimRig r = rig();
        std::shared_ptr<SimLog> log = r.sim->log;
        const ShadowSettings s = r.settings();
        auto* hc2 = new HardwareController(st);
        hc2->setTestHooks(s.armSleepMs, s.paceSleepMs, true);
        r.bench->connect();
        hc2->adopt(std::move(r.bench));
        hc2->bench()->command_duty(0.2);
        const double before = log->duties.back();
        delete hc2;
        check(before == 0.2 && log->duties.back() == 0.0, name("closing the program with the link up commands throttle 0 first"), QString("last before %1, after %2").arg(before).arg(log->duties.back()));
    }

    // b. a paced run with the default 0.5 s tick, keep-alive on; items 1 and 2 on its tab
    {
        SimRig r = rig();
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
              name("a paced shadow run with the default 0.5 s tick completes with keep-alive, no LINK_TIMEOUT, the applied throttle follows the scaled profile (peak 0.25)"),
              QString("%1 rows, %2 commands, %3 compared, bridge output peak %4, peak current %5 A").arg(o.t.size()).arg(log.arrivals.size()).arg(compared).arg(log.maxOut, 0, 'f', 3).arg(peak, 0, 'f', 3));

        // items 1 and 2 on the run
        const QString note = st.showStudy(shadowStudy(o, "serial bench COM5", false)) && shadowTab(st) ? shadowTab(st)->result().note : QString();
        const bool noTempLine = note.contains("no temperature sensor");
        bool rpmGraded = false;
        for (const SignalGrade& g : o.grades) rpmGraded = rpmGraded || g.signal == "rpm";
        const bool zeroLine = note.contains("The bridge reports speed 0 while driving: it has no valid speed estimate") && note.contains("Speed is not compared.");
        if (dc) {
            check(o.noTemperature && noTempLine && o.speedNotCompared && zeroLine && !rpmGraded && o.grades.size() == 2,
                  name("the run of a bench with no temperature sensor and speed 0 says so in the tab and leaves temperature and speed out of the grade"),
                  QString("grades %1, note lines %2").arg(o.grades.size()).arg(note.count('\n') + 1));
        } else {
            check(!o.noTemperature && !noTempLine && !o.speedNotCompared && !zeroLine && rpmGraded && o.grades.size() == 3,
                  name("the run has a temperature and a speed reading: no such line, all three signals graded"));
        }
    }
    if (dc) {  // speed from the coast window: with k_e set it is compared, with two disagreeing window samples it reads 0
        auto speedRun = [&](bool ke, double disagreeV, int method) {
            SimRig r = rig();
            r.bench->connect();
            if (ke) r.sim->b.cfg.ke_v_s_per_rad = 0.0104;  // the stand-in's own constant, so the estimate agrees by construction
            r.sim->b.cfg.emf_method = method;
            r.sim->windowDisagreeV = disagreeV;
            return runShadow(*r.bench, r.settings(), true, never);
        };
        auto graded = [](const ShadowOutcome& o) {
            for (const SignalGrade& g : o.grades)
                if (g.signal == "rpm") return true;
            return false;
        };
        const ShadowOutcome good = speedRun(true, 0.0, BR_EMF_WINDOW);
        check(good.error.isEmpty() && !good.speedNotCompared && graded(good) && good.noTemperature,
              name("with k_e set the coast window gives a valid speed, it is compared (and the missing temperature sensor is still noted)"), QString("%1 graded signals").arg(good.grades.size()));
        const ShadowOutcome bad = speedRun(true, 0.5, BR_EMF_WINDOW);  // 0.5 V between the two samples, the tolerance is 0.15 V
        st.showStudy(shadowStudy(bad, "serial bench COM5", false));
        check(bad.error.isEmpty() && bad.speedNotCompared && !graded(bad) && bad.grades.size() == 2 && shadowTab(st) && shadowTab(st)->result().note.contains("no valid speed estimate"),
              name("two window samples that disagree: the bridge reports speed 0, the tab says so and speed is left out of the grade"));
        const ShadowOutcome inPwm = speedRun(true, 0.0, BR_EMF_IN_PWM);
        check(inPwm.error.isEmpty() && !inPwm.speedNotCompared && graded(inPwm), name("the alternative method BR_EMF_IN_PWM also gives a speed that is compared"));
    }

    // c. the same run without keep-alive: the bridge disarms
    {
        SimRig r = rig();
        r.bench->connect();
        ShadowSettings s = r.settings();
        s.keepAlive = false;
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        check(o.bridgeStop && o.statusNames.contains("link timeout") && (r.sim->log->statusSeen & BR_ST_LINK_TIMEOUT) && o.reason.contains("link timeout") && o.t.size() < 60,
              name("the same run without keep-alive ends with LINK_TIMEOUT decoded in the message (the keep-alive check can fail)"), o.reason);
    }

    // d. the throttle ceiling
    {
        SimRig r = rig();
        r.bench->connect();
        ShadowSettings s = r.settings();
        s.ceiling = 0.60;
        r.sim->b.cfg.duty_max = 0.30;  // the bridge's own maximum is lower than the ceiling
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        check(o.bridgeStop && o.statusNames.contains("duty limited") && o.hint.contains("duty_max") && o.hint.contains("lower than the throttle ceiling") && o.t.size() < 60,
              name("ceiling 0.60 against duty_max 0.30 stops the run at DUTY_LIMITED and the message names the bridge's limit"), o.reason);
    }

    // e. over-current trip during a run, then refusal until the cause is gone
    {
        SimRig r = rig();
        SimBridge* sim = r.sim;
        r.bench->connect();
        const ShadowSettings s = r.settings();
        sim->b.cfg.i_max_a = iTrip;  // half of what the healthy run draws at its peak
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        sim->advance(100);
        const SimLog& log = *sim->log;
        const bool tripped = o.bridgeStop && o.statusNames.contains("over-current") && o.reason.contains("over-current") && log.tripAtMs >= 0;
        const bool ramp = log.zeroAfterTripMs >= 0 && log.zeroAfterTripMs - log.tripAtMs <= 80 && sim->b.sup.out == 0.0;
        check(tripped && ramp, name("an over-current (limit lowered to half the peak current) trips the bridge during a run, the run stops with \"over-current\", the output reaches 0 within its trip ramp"),
              QString("%1, ramp %2 ms").arg(o.reason).arg(log.zeroAfterTripMs - log.tripAtMs));

        sim->extraCurrent = 100.0;  // the cause is still there
        const ShadowOutcome refused = runShadow(*r.bench, s, true, never);
        const bool noStart = !refused.error.isEmpty() && refused.error.contains("did not arm") && refused.error.contains("over-current") && refused.t.empty();
        sim->extraCurrent = 0.0;
        sim->b.cfg.i_max_a = iHealthy;  // the cause is gone
        const ShadowOutcome again = runShadow(*r.bench, s, true, never);
        check(noStart && again.error.isEmpty() && again.reason == "done" && !again.t.empty(),
              name("after the trip a new run is refused while the cause is there, and starts again once arming succeeds after the cause is gone"), refused.error.left(80));
    }

    // f. the temperature sensor stops delivering: a trip with a sensor, nothing without one
    {
        SimRig r = rig();
        SimBridge* sim = r.sim;
        r.bench->connect();
        ShadowSettings s = r.settings();
        int calls = 0;
        s.paceSleepMs = [sim, &calls](int ms) {
            if (++calls == 20) sim->tempDelivered = false;  // about 2 s into the run: the reading goes stale after 3 s more
            sim->advance(ms + 16);
        };
        const ShadowOutcome o = runShadow(*r.bench, s, true, never);
        if (!dc)
            check(o.bridgeStop && o.statusNames.contains("temperature sensor failed") && (sim->log->statusSeen & BR_ST_SENSOR_TEMP) && o.t.size() < 60,
                  name("a temperature sensor that stops delivering trips the bridge, the run stops with \"temperature sensor failed\""), o.reason);
        else
            check(!o.bridgeStop && o.reason == "done" && !(sim->log->statusSeen & (BR_ST_SENSOR_TEMP | BR_ST_OVERTEMP)),
                  name("no temperature sensor to lose: the same event changes nothing, the run completes and bits 8 and 32 never occur"), o.reason);
    }

    // g. Stop in the middle of a run
    {
        SimRig r = rig();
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
              name("Stop during a run, the bridge's output ramps to 0 and the partial rows are shown in the Shadow Run tab"),
              QString("%1 rows, output %2 at the end of the run, 0 400 ms later").arg(o.t.size()).arg(outAtStop, 0, 'f', 3));
        if (!dc)
            check(tab && tab->result().note.contains("peak throttle of 0.25"), name("the Shadow Run tab of a real bench states the scaling"), tab ? tab->result().note.section('\n', 1, 1) : QString("no tab"));
    }

    // jog: dead-man control against the simulated firmware
    {
        SimRig r = rig();
        SimBridge* sim = r.sim;
        std::shared_ptr<SimLog> log = sim->log;
        const ShadowSettings s = r.settings();
        hw->setTestHooks(s.armSleepMs, s.paceSleepMs, true);
        r.bench->connect();
        hw->adopt(std::move(r.bench));
        QDoubleSpinBox* spin = w.jogSpin();
        hw->setParam("shd|ceiling", 0.25);
        spin->setValue(0.20);
        const std::size_t beforeJog = log->duties.size();

        // the checklist comes before the first jog or run of the session, and that press does not jog
        auto shown = std::make_shared<bool>(false);
        confirmChecklistLater(shown);
        hw->jogPress();
        const bool askedNow = *shown;
        if (!askedChecklistBefore) check(askedNow && !hw->jogging(), name("the first jog of the session asks the safety checklist, and that press does not jog"));
        else check(!askedNow, name("a later jog does not ask the checklist again (one confirmation covers jog and run)"));
        if (!hw->jogging()) hw->jogPress();

        // hold at 0.20: arming first, then the throttle rises within the rise limit
        std::vector<double> outs;
        double stepMax = 0.0;
        for (int k = 0; k < 60; ++k) {
            hw->jogTick();
            sim->advance(90);
            outs.push_back(sim->b.sup.out);
            if (k > 0) stepMax = std::max(stepMax, outs[k] - outs[k - 1]);
        }
        double jogMax = 0.0;
        for (std::size_t i = beforeJog; i < log->duties.size(); ++i) jogMax = std::max(jogMax, log->duties[i]);
        check(hw->jogging() && std::abs(sim->b.sup.out - 0.20) < 1e-9 && *std::max_element(outs.begin(), outs.end()) <= 0.20 + 1e-9 && stepMax <= 10 * sim->b.cfg.rise_step + 1e-9 &&
                  std::abs(jogMax - 0.20) < 1e-9,
              name("holding Jog at 0.20: the bridge is armed first, its applied throttle reaches 0.20 within its rise limit and never goes above"),
              QString("output %1, largest step per 100 ms %2, commanded %3").arg(sim->b.sup.out).arg(stepMax, 0, 'f', 3).arg(jogMax));

        // releasing: the command goes to 0 at once, the output follows
        hw->jogRelease();
        const bool cmdZero = log->duties.back() == 0.0;
        sim->advance(600);
        check(!hw->jogging() && cmdZero && sim->b.sup.out == 0.0, name("releasing Jog sends duty 0 at once, the bridge's output goes to 0"));

        // not held: nothing but duty 0 on the wire, before and after
        const std::size_t afterJog = log->duties.size();
        for (int i = 0; i < 5; ++i) {
            hw->pollMonitor();
            sim->advance(190);
        }
        hw->jogTick();  // a stray tick after the release does nothing
        bool zerosOutside = true;
        for (std::size_t i = 0; i < log->duties.size(); ++i)
            if (i < beforeJog || i >= afterJog) zerosOutside = zerosOutside && log->duties[i] == 0.0;
        check(zerosOutside && log->duties.size() > afterJog, name("nothing but duty 0 is sent while the button is not held (before the jog, after the release, with the monitor running)"));

        // the ceiling is a hard limit of the jog
        hw->setParam("shd|ceiling", 0.10);
        spin->setValue(0.45);
        const bool clamped = std::abs(spin->maximum() - 0.10) < 1e-12 && spin->value() <= 0.10 + 1e-12;
        const std::size_t c0 = log->duties.size();
        hw->jogPress();
        for (int k = 0; k < 40; ++k) {
            hw->jogTick();
            sim->advance(90);
        }
        double top = 0.0;
        for (std::size_t i = c0; i < log->duties.size(); ++i) top = std::max(top, log->duties[i]);
        hw->jogRelease();
        check(clamped && top <= 0.10 + 1e-9 && top > 0.0 && sim->log->maxOut <= 0.20 + 1e-9, name("the jog never exceeds the throttle ceiling: the box is limited to 0.10 and the highest command is 0.10"),
              QString("highest command %1").arg(top));
        sim->advance(600);
        hw->setParam("shd|ceiling", 0.25);
        spin->setValue(0.20);

        // a trip of the bridge during the jog ends it with the decoded status
        hw->jogPress();
        for (int k = 0; k < 40; ++k) {
            hw->jogTick();
            sim->advance(90);
        }
        const bool drivingBefore = hw->jogging() && sim->b.sup.out > 0.1;
        sim->extraCurrent = 100.0;
        for (int k = 0; k < 4 && hw->jogging(); ++k) {
            hw->jogTick();
            sim->advance(90);
        }
        check(drivingBefore && !hw->jogging() && hw->lastJogMessage().contains("over-current") && log->duties.back() == 0.0,
              name("a trip of the bridge during the jog ends it with the decoded status and duty 0"), hw->lastJogMessage());
        sim->extraCurrent = 0.0;

        // Disconnect during a jog: duty 0 first
        hw->disconnectBench();
        noHooks(hw);
    }
    if (!dc) {  // the jog stops when a hold is lost: the same on both profiles, done once with the real button
        auto* hc2 = new HardwareController(st);
        SimRig r(profile, iHealthy);
        std::shared_ptr<SimLog> log = r.sim->log;
        SimBridge* sim = r.sim;
        const ShadowSettings s = r.settings();
        hc2->setTestHooks(s.armSleepMs, s.paceSleepMs, true);
        r.bench->connect();
        hc2->adopt(std::move(r.bench));
        // the button: mouse down and up, Space, focus lost, window deactivated
        JogButton b("Jog");
        int downs = 0, ups = 0;
        QObject::connect(&b, &JogButton::holdChanged, [&](bool on) { (on ? downs : ups)++; });
        auto mouse = [&](QEvent::Type t) {
            QMouseEvent e(t, QPointF(5, 5), QPointF(5, 5), QPointF(5, 5), Qt::LeftButton, t == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton, Qt::NoModifier);
            QApplication::sendEvent(&b, &e);
        };
        auto key = [&](QEvent::Type t, bool autorepeat = false) {
            QKeyEvent e(t, Qt::Key_Space, Qt::NoModifier, " ", autorepeat);
            QApplication::sendEvent(&b, &e);
        };
        mouse(QEvent::MouseButtonPress);
        const bool d1 = b.held();
        mouse(QEvent::MouseButtonRelease);
        key(QEvent::KeyPress);
        key(QEvent::KeyPress, true);  // auto repeat changes nothing
        const bool d2 = b.held() && downs == 2;
        key(QEvent::KeyRelease);
        key(QEvent::KeyPress);
        QFocusEvent out(QEvent::FocusOut);
        QApplication::sendEvent(&b, &out);
        const bool d3 = !b.held();
        key(QEvent::KeyPress);
        QEvent deact(QEvent::WindowDeactivate);
        QApplication::sendEvent(&b, &deact);
        const bool d4 = !b.held();
        mouse(QEvent::MouseButtonPress);
        b.setEnabled(false);
        const bool d5 = !b.held();
        check(d1 && d2 && d3 && d4 && d5 && downs == ups && downs == 5, "Jog button: released with the mouse, Space released, focus lost, window deactivated, or disabled: every hold ends with holdChanged(false)",
              QString("%1 holds, %2 releases").arg(downs).arg(ups));
        delete hc2;  // closing with the link up
        check(log->duties.back() == 0.0, "closing the program after a jog session leaves duty 0 as the last command");
        (void)sim;
    }
}
}  // namespace

void runBridgeTests(Studio& st)
{
    HardwareController* hw = st.hardware();
    MainWindow& w = st.window();

    // the table of the app is the table of the header
    {
        const unsigned want[11] = {BR_ST_OVERCURRENT, BR_ST_OVERVOLTAGE, BR_ST_UNDERVOLTAGE, BR_ST_OVERTEMP, BR_ST_SENSOR_POWER, BR_ST_SENSOR_TEMP,
                                   BR_ST_OVERSPEED,   BR_ST_LINK_TIMEOUT, BR_ST_NOT_ARMED,    BR_ST_WDG_RESET, BR_ST_DUTY_LIMITED};
        bool same = true;
        for (int i = 0; i < 11; ++i) same = same && kStatusBits[i].value == want[i];
        check(same && statusText(0x108) == "over-temperature, not armed", "status table: the 11 values equal the BR_ST_* defines of bridge_core.h, 0x108 decodes to \"over-temperature, not armed\"",
              statusText(0x108));
    }

    runProfile(st, BR_PROFILE_ESC, false);
    runProfile(st, BR_PROFILE_DCMOTOR, true);

    // a status with a bit the table does not know
    {
        noHooks(hw);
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

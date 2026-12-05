#include "shadowrun.hpp"

#include "benchstatus.hpp"
#include "bridge_core.h"
#include "studies.hpp"

#include "aether/bench_demos.hpp"
#include "aether/supply.hpp"

#include <QElapsedTimer>
#include <QThread>
#include <algorithm>
#include <cmath>
#include <exception>

namespace {
// shadow_run commands throttle 0 in its catch block, and when the link is gone that command throws too and replaces the
// original exception. This forwarder keeps the first one, which is the one that says what happened. It also remembers the
// command of the tick (the keep-alive frames repeat it) and the last non-zero status the bench answered.
struct RunBench : aether::BenchInterface {
    explicit RunBench(aether::BenchInterface& b) : inner(b) {}
    aether::BenchInterface& inner;
    QString first;
    double lastDuty = 0.0, lastUBus = 24.0;
    unsigned statusSeen = 0;
    bool sawNoTemp = false;  // an answer carried BR_TEMP_NONE_C
    void connect() override { inner.connect(); }
    void disconnect() override { inner.disconnect(); }
    void command_duty(double d, double u) override
    {
        lastDuty = d;
        lastUBus = u;
        try {
            inner.command_duty(d, u);
        } catch (const std::exception& e) {
            if (first.isEmpty()) first = QString::fromUtf8(e.what());
            throw;
        }
    }
    aether::Telemetry read_telemetry() override
    {
        try {
            const aether::Telemetry t = inner.read_telemetry();
            if (t.status != 0) statusSeen = static_cast<unsigned>(t.status);
            if (t.temp_c == BR_TEMP_NONE_C) sawNoTemp = true;
            return t;
        } catch (const std::exception& e) {
            if (first.isEmpty()) first = QString::fromUtf8(e.what());
            throw;
        }
    }
};

// A real wait: `ms` of wall time in short steps so that Stop is seen, or the test's simulated clock.
void sleepFor(const std::function<void(int)>& hook, int ms, const std::atomic<bool>& stop)
{
    if (hook) {
        hook(ms);
        return;
    }
    QElapsedTimer clock;
    clock.start();
    while (clock.elapsed() < ms && !stop) QThread::msleep(std::min<qint64>(20, ms - clock.elapsed()));
}

// The demo profile with every throttle multiplied so that its peak is `peak`.
aether::Profile scaledTo(aether::Profile p, double peak)
{
    double top = 0.0;
    for (const auto& seg : p) top = std::max(top, seg.throttle);
    if (top > 0.0)
        for (auto& seg : p) seg.throttle *= peak / top;
    return p;
}

// The sentence for a stop on one status word. The hint for DUTY_LIMITED is the one the owner needs: the bridge's own limit is
// lower than the ceiling.
QString stopHint(unsigned status, double ceiling)
{
    if (status & 0x400u)
        return QString("The bridge's own limit is lower than the throttle ceiling of %1: lower the ceiling, or raise duty_max in the firmware "
                       "configuration (br_config_default in firmware/bench_bridge/core/conv.c).")
            .arg(ceiling, 0, 'f', 2);
    return {};
}

const char* unitOf(const std::string& signal) { return signal == "u_bus" ? "V" : signal == "i_dc" ? "A" : "rpm"; }
}  // namespace

ArmingSteps::Result ArmingSteps::step(aether::BenchInterface& bench, double uBus, QString* why, unsigned* status, aether::Telemetry* tlm)
{
    bench.command_duty(0.0, uBus);
    const aether::Telemetry t = bench.read_telemetry();
    if (tlm) *tlm = t;
    const unsigned st = static_cast<unsigned>(t.status);
    if (status) *status = st;
    if (st == 0 && zeroSince_ < 0) zeroSince_ = t_;
    const bool failed = (st != 0 && zeroSince_ >= 0) /* it was fine, now something is wrong */ || (zeroSince_ < 0 && t_ >= kArmTimeoutMs);
    if (failed) {
        if (why)
            *why = QString("The bench bridge did not arm: status %1 (%2). It arms only when every sensor is healthy and a duty 0 command arrives after the cause is gone.")
                       .arg(statusHex(st), statusText(st));
        return Failed;
    }
    if (zeroSince_ >= 0 && t_ - zeroSince_ >= kArmHoldMs) return Armed;
    t_ += kKeepAliveMs;
    return Pending;
}

bool armBench(aether::BenchInterface& bench, const ShadowSettings& s, const std::atomic<bool>& stop, QString* why, unsigned* status)
{
    ArmingSteps a;
    for (;;) {
        const ArmingSteps::Result r = a.step(bench, s.uBus, why, status);
        if (r == ArmingSteps::Armed) return true;
        if (r == ArmingSteps::Failed) return false;
        if (stop) {
            if (why) *why = "stopped while arming";
            return false;
        }
        sleepFor(s.armSleepMs, kKeepAliveMs, stop);
    }
}

ShadowOutcome runShadow(aether::BenchInterface& bench, const ShadowSettings& s, bool realTime, const std::atomic<bool>& stop)
{
    ShadowOutcome out;
    RunBench guarded(bench);
    out.real = realTime;
    auto zero = [&] {
        try {
            bench.command_duty(0.0, s.uBus);
        } catch (const std::exception&) {
        }
    };
    try {
        if (realTime) {  // a bridge that is not armed would answer NOT_ARMED to the first tick
            QString why;
            unsigned st = 0;
            if (!armBench(guarded, s, stop, &why, &st)) {
                if (stop) {
                    out.stopped = true;
                    out.reason = why;
                    zero();
                    return out;
                }
                out.error = why;
                out.reason = "not started: " + why;
                out.benchStatus = st;
                out.statusNames = statusText(st);
                zero();
                return out;
            }
        }
        const auto model = aether::make_nominal_powertrain();
        aether::Supply supply(s.uBus, s.rSource);  // config A: bench supply, no pack
        model->powertrain.pack = &supply;

        aether::ShadowOptions o;
        o.dt = s.dt;
        o.u_bus = s.uBus;
        o.i_limit = s.iLimit;
        o.max_step = s.maxStep;
        o.duty_gain = s.dutyGain;
        o.drain = s.drain;
        o.should_stop = [&] { return stop.load(); };  // asked once per tick before the throttle is commanded
        // Real bench: the dwell of a tick is cut into steps of kKeepAliveMs. Every step but the last repeats the command (the bridge
        // disarms when it hears nothing for 500 ms, the default tick is 500 ms) and reads the answer; a non-zero status stops the wait
        // early. The last step sends the command whose answer shadow_run reads, so the row is a measurement from the end of the dwell.
        o.wait = [&](double dt) {
            ++out.ticks;
            if (!realTime) return;
            int left = static_cast<int>(std::lround(dt * 1000.0));
            while (left > 0) {
                const int step = std::min(left, kKeepAliveMs);
                sleepFor(s.paceSleepMs, step, stop);
                left -= step;
                if (!s.keepAlive || left == 0) continue;  // (no keep-alive: test only)
                guarded.command_duty(guarded.lastDuty, guarded.lastUBus);
                if (guarded.read_telemetry().status != 0) break;  // the final command below lets shadow_run see it too
            }
            if (s.keepAlive) guarded.command_duty(guarded.lastDuty, guarded.lastUBus);
        };

        aether::Profile profile = aether::shadow_demo_profile();
        if (realTime) {
            profile = scaledTo(profile, s.ceiling);
            out.ceiling = s.ceiling;
        }
        const aether::ShadowRun run = aether::shadow_run(guarded, model->powertrain, profile, o);
        out.reason = QString::fromStdString(run.reason);
        if (realTime && !run.stopped && guarded.statusSeen != 0 && run.reason.rfind("bench fault flag", 0) == 0) {
            out.bridgeStop = true;
            out.benchStatus = guarded.statusSeen;
            out.statusNames = statusText(out.benchStatus);
            out.reason = QString("stopped by the bridge: %1 (status %2) at t=%3 s")
                             .arg(out.statusNames, statusHex(out.benchStatus))
                             .arg(static_cast<double>(run.rows.empty() ? 0.0 : run.rows.back().t), 0, 'f', 1);
            out.hint = stopHint(out.benchStatus, s.ceiling);
        }
        out.stopped = run.stopped;
        out.stopT = static_cast<double>(run.rows.size()) * s.dt;  // the tick that did not run
        for (const aether::ShadowRow& r : run.rows) {
            out.t.push_back(r.t);
            out.throttle.push_back(r.throttle);
            out.realU.push_back(r.real_u_bus);
            out.simU.push_back(r.sim_u_bus);
            out.realI.push_back(r.real_i_dc);
            out.simI.push_back(r.sim_i_dc);
            out.realRpm.push_back(r.real_rpm);  // cleared below when the bridge has no speed
            out.simRpm.push_back(r.sim_rpm);
        }
        out.noTemperature = guarded.sawNoTemp;
        // The back-EMF speed of the DC profile is exactly 0 whenever the bridge has no valid estimate (k_e not set, the two samples of
        // the coast window disagree, the result is too old, not RUNNING, duty above emf_duty_max, a braking driver). Reported speed
        // exactly 0 on every row with a current above zero is "no speed", not a measurement: it is not compared and not plotted.
        if (realTime) {
            int loaded = 0, zeroSpeed = 0;
            for (const aether::ShadowRow& r : run.rows)
                if (r.real_i_dc > 0.0) {
                    ++loaded;
                    zeroSpeed += r.real_rpm == 0.0;
                }
            out.speedNotCompared = loaded > 0 && zeroSpeed == loaded;
        }
        std::vector<aether::ShadowRow> graded = run.rows;
        if (out.speedNotCompared) {
            for (aether::ShadowRow& r : graded) r.real_rpm = r.sim_rpm;  // error 0: dropped from the result below
            out.realRpm.clear();
        }
        aether::Summary g = aether::grade(graded);
        if (out.speedNotCompared) {  // take the rpm rows out again (they all passed with error 0, so the verdict is not changed)
            for (auto it = g.by_signal.begin(); it != g.by_signal.end();)
                if (it->signal == "rpm") {
                    g.n_rows -= it->n;
                    g.n_pass -= it->n - it->n_fail;
                    g.n_fail -= it->n_fail;
                    it = g.by_signal.erase(it);
                } else {
                    ++it;
                }
        }
        out.verdict = QString::fromStdString(g.verdict);
        out.nRows = g.n_rows;
        out.nPass = g.n_pass;
        out.nFail = g.n_fail;
        for (const aether::SignalSummary& b : g.by_signal) {
            SignalGrade sg;
            sg.signal = QString::fromStdString(b.signal);
            sg.unit = unitOf(b.signal);
            sg.n = b.n;
            sg.nFail = b.n_fail;
            sg.bias = b.mean_error;
            sg.scatter = b.spread;
            sg.worst = b.worst_error;
            sg.worstPoint = QString::fromStdString(b.worst_point);
            sg.systematic = b.systematic;
            out.grades.push_back(sg);
        }
    } catch (const std::exception& e) {
        out.error = guarded.first.isEmpty() ? QString::fromUtf8(e.what()) : guarded.first;
        out.reason = "ended by an error: " + out.error;
        zero();
    }
    return out;
}

StudyResult shadowStudy(const ShadowOutcome& o, const QString& benchName, bool virtualBench)
{
    StudyResult r;
    r.name = studies::kShadowRun;
    QString stopped;
    if (o.bridgeStop && !o.t.isEmpty())
        stopped = QString("Run stopped by the bridge at t = %1 s: %2 (status %3). The traces are partial.\n")
                      .arg(o.t.last(), 0, 'f', 1).arg(o.statusNames, statusHex(o.benchStatus));
    else if (o.stopped)
        stopped = QString("Run stopped by the user at t = %1 s, the traces are partial.\n").arg(o.stopT, 0, 'f', 1);
    if (o.real) {  // two lines: the scaling is part of what was run
        r.note = stopped + QString("Bench: %1. Demo profile scaled to a peak throttle of %2.\n").arg(benchName).arg(o.ceiling, 0, 'f', 2) +
                 "Model: nominal powertrain of the layer on a lab supply (config A), not the loaded vehicle.";
    } else {
        r.note = stopped + QString("Bench: %1. Model: nominal powertrain of the layer on a lab supply (config A), shadow_demo_profile, not the loaded vehicle.").arg(benchName);
    }
    if (o.noTemperature) r.note += "\nThe bench has no temperature sensor: TEMP_C reads the no-sensor value, so temperature is neither shown nor compared.";
    if (o.speedNotCompared)
        r.note += "\nThe bridge reports speed 0 while driving: it has no valid speed estimate (k_e not set, or motor current still flowing)."
                  "\nSpeed is not compared.";
    else if (o.real && !o.realRpm.isEmpty()) {
        // the bridge's profile is not known to the app: say it for the DC profile, with the firmware's default window
        br_config d;
        br_config_default_dcmotor(&d);
        r.note += QString("\nA bridge in the DC profile spends about %1 % of the duty on its back-EMF window (%2 ms every %3 ms): the motor gets that much less drive than commanded.")
                      .arg(100.0 * d.emf_window_ms / d.emf_window_period_ms, 0, 'f', 0).arg(d.emf_window_ms).arg(d.emf_window_period_ms);
    }
    if (virtualBench) r.caution = "Real series: virtual bench (emulator with deliberately offset parameters), not hardware data.";
    const QString x = "Time (s)";
    auto add = [&](const QString& title, const QString& a, const QVector<double>& ya, const QString& b = {}, const QVector<double>& yb = {}) {
        StudyPlot p;
        p.title = title;
        p.xTitle = x;
        StudySeries s1;
        s1.name = a;
        s1.x = o.t;
        s1.y = ya;
        p.series.push_back(s1);
        if (!b.isEmpty()) {
            StudySeries s2;
            s2.name = b;
            s2.x = o.t;
            s2.y = yb;
            s2.style = SeriesStyle::Dashed;
            p.series.push_back(s2);
        }
        r.plots.push_back(p);
    };
    add("Throttle after the slew limit (-)", "throttle", o.throttle);
    add("Bus voltage (V)", "real_u_bus", o.realU, "sim_u_bus", o.simU);
    add("Pack current (A)", "real_i_dc", o.realI, "sim_i_dc", o.simI);
    if (o.speedNotCompared)
        add("Speed (bridge estimate or sensor)", "sim_rpm", o.simRpm);  // the bridge's 0 is not a measurement: only the model is drawn
    else
        add(o.real ? "Speed (bridge estimate or sensor)" : "Shaft speed (rpm)", "real_rpm", o.realRpm, "sim_rpm", o.simRpm);

    r.readout.header = {"Quantity", "Value"};
    r.readout.rows = {{"Run ended", o.reason},
                      {"Ticks logged", QString::number(o.t.size())},
                      {"Overall verdict", o.verdict.isEmpty() ? "--" : o.verdict},
                      {"PASS / FAIL rows", QString("%1 / %2 of %3").arg(o.nPass).arg(o.nFail).arg(o.nRows)}};
    r.perSignal.title = "Bias against scatter per signal (grade)";
    r.perSignal.header = {"Signal", "Rows", "Bias", "Scatter", "Worst", "Verdict"};
    for (const SignalGrade& g : o.grades)
        r.perSignal.rows.push_back({g.signal, QString::number(g.n), num(g.bias, 3, g.unit), num(g.scatter, 3, g.unit),
                                  num(g.worst, 3, g.unit) + " at " + g.worstPoint,
                                  QString(g.systematic ? "systematic" : "scatter") + (g.nFail ? QString(", %1 FAIL").arg(g.nFail) : QString())});
    return r;
}

#include "shadowrun.hpp"

#include "studies.hpp"

#include "aether/bench_demos.hpp"
#include "aether/supply.hpp"

#include <QElapsedTimer>
#include <QThread>
#include <exception>

namespace {
// shadow_run commands throttle 0 in its catch block, and when the link is gone that command throws too and replaces the
// original exception. This forwarder keeps the first one, which is the one that says what happened.
struct FirstError : aether::BenchInterface {
    explicit FirstError(aether::BenchInterface& b) : inner(b) {}
    aether::BenchInterface& inner;
    QString first;
    void connect() override { inner.connect(); }
    void disconnect() override { inner.disconnect(); }
    void command_duty(double d, double u) override
    {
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
            return inner.read_telemetry();
        } catch (const std::exception& e) {
            if (first.isEmpty()) first = QString::fromUtf8(e.what());
            throw;
        }
    }
};

const char* unitOf(const std::string& signal) { return signal == "u_bus" ? "V" : signal == "i_dc" ? "A" : "rpm"; }
}  // namespace

ShadowOutcome runShadow(aether::BenchInterface& bench, const ShadowSettings& s, bool realTime, const std::atomic<bool>& stop)
{
    ShadowOutcome out;
    FirstError guarded(bench);
    auto zero = [&] {
        try {
            bench.command_duty(0.0, s.uBus);
        } catch (const std::exception&) {
        }
    };
    try {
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
        o.wait = [&](double dt) {
            ++out.ticks;
            if (!realTime) return;
            QElapsedTimer clock;
            clock.start();
            while (clock.elapsed() < dt * 1000.0 && !stop) QThread::msleep(20);
        };

        const aether::ShadowRun run = aether::shadow_run(guarded, model->powertrain, aether::shadow_demo_profile(), o);
        out.reason = QString::fromStdString(run.reason);
        out.stopped = run.stopped;
        out.stopT = static_cast<double>(run.rows.size()) * s.dt;  // the tick that did not run
        for (const aether::ShadowRow& r : run.rows) {
            out.t.push_back(r.t);
            out.throttle.push_back(r.throttle);
            out.realU.push_back(r.real_u_bus);
            out.simU.push_back(r.sim_u_bus);
            out.realI.push_back(r.real_i_dc);
            out.simI.push_back(r.sim_i_dc);
            out.realRpm.push_back(r.real_rpm);
            out.simRpm.push_back(r.sim_rpm);
        }
        const aether::Summary g = aether::grade(run.rows);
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
    const QString stopped = o.stopped ? QString("Run stopped by the user at t = %1 s, the traces are partial.\n").arg(o.stopT, 0, 'f', 1) : QString();
    r.note = stopped + QString("Bench: %1. Model: nominal powertrain of the layer on a lab supply (config A), shadow_demo_profile, not the loaded vehicle.").arg(benchName);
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
    add("Shaft speed (rpm)", "real_rpm", o.realRpm, "sim_rpm", o.simRpm);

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

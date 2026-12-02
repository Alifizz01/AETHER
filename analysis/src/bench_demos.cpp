#include "aether/bench_demos.hpp"

#include "aether/pyformat.hpp"
#include "aether/supply.hpp"

namespace aether {

std::unique_ptr<PowertrainRig> make_nominal_powertrain() {
    const Cell_simple cell("NMC", 3.0, 0.020, 4.2, 3.0, 35.0);
    const Inverter inv("ESC", 45.0, 30.0, 0.005);
    const Motor mot("Motor", 0.0106, 0.060, 0.8, 7, 35.0, 26.0);
    const Propeller prop("10x4.5", 10.0, 4.5, 0.10, 0.0075);
    return std::make_unique<PowertrainRig>(cell, 6, 2, 0.010, inv, mot, prop);
}

std::vector<BenchMeasurement> run_bench_campaign(BenchInterface& bench, const Spec& spec) {
    std::vector<BenchMeasurement> measurements;
    for (const auto& pt : spec.points) {
        const double duty = pt.duty;
        const double u_bus = 24.0;
        const Telemetry tlm = bench.command_and_read(duty, u_bus);
        BenchMeasurement m;
        m.id = pt.id;
        m.duty = duty;
        m.u_bus = tlm.u_bus;
        m.i_dc = tlm.i_dc;
        m.p_dc = tlm.u_bus * tlm.i_dc;
        m.rpm = tlm.rpm;
        m.temp_c = tlm.temp_c;
        m.status = tlm.status;
        measurements.push_back(m);
    }
    return measurements;
}

BenchSilResult bench_sil_demo(BenchInterface& bench, const Spec& spec, const std::string& config) {
    BenchSilResult out;
    const auto model = make_nominal_powertrain();
    out.measurements = run_bench_campaign(bench, spec);

    // model predictions (frozen payload structure)
    Frozen frozen;
    frozen.spec_id = spec.id;
    frozen.model_fingerprint = "nominal_sil_v1";
    for (const auto& pt : spec.points) {
        const Point solved = model->powertrain.solve_loaded(pt.duty);
        BenchPrediction p;
        p.id = pt.id;
        p.duty = pt.duty;
        p.i_dc = solved.i_dc;
        p.rpm = solved.rpm;
        p.u_bus = solved.u_dc;
        p.temp_c = 25.0;
        p.p_dc = solved.i_dc * solved.u_dc;
        out.predictions.push_back(p);
        frozen.predictions.push_back({p.id, {{"duty", p.duty}, {"i_dc", p.i_dc}, {"rpm", p.rpm}, {"u_bus", p.u_bus},
                                             {"temp_c", p.temp_c}, {"p_dc", p.p_dc}}});
    }

    std::vector<Record> measured;
    for (const auto& m : out.measurements)
        measured.push_back({m.id, {{"duty", m.duty}, {"u_bus", m.u_bus}, {"i_dc", m.i_dc}, {"p_dc", m.p_dc},
                                   {"rpm", m.rpm}, {"temp_c", m.temp_c}, {"status", static_cast<double>(m.status)}}});

    out.rows = compare(frozen, measured, spec, config);
    out.summary = summary(out.rows);
    out.report = format_report(out.rows, out.summary, spec, config);
    return out;
}

Profile shadow_demo_profile() {
    return {{4, 0.2}, {4, 0.4}, {4, 0.55}, {4, 0.7}, {4, 0.55}, {4, 0.4}, {4, 0.2}, {2, 0.0}};
}

ShadowDemoResult shadow_demo(BenchInterface& bench, double u_bus, double r_source, double i_limit,
                             std::function<void(double)> wait) {
    const auto model = make_nominal_powertrain();
    Supply supply(u_bus, r_source);                  // config A: bench supply, no pack
    model->powertrain.pack = &supply;

    ShadowOptions o;
    o.u_bus = u_bus;
    o.i_limit = i_limit;
    o.wait = std::move(wait);

    ShadowDemoResult out;
    out.run = shadow_run(bench, model->powertrain, shadow_demo_profile(), o);
    out.grade = grade(out.run.rows);

    static const char* units[3] = {"V", "A", "rpm"};
    for (const auto& r : out.run.rows) {
        out.t_s.push_back(r.t);
        out.throttle.push_back(r.throttle);
    }
    for (int s = 0; s < 3; ++s) {
        ShadowDemoSignal sig;
        sig.signal = SHADOW_SIGNALS[s];
        sig.unit = units[s];
        sig.y_label = sig.signal + " [" + sig.unit + "]";
        for (const auto& r : out.run.rows) {
            sig.real.push_back(s == 0 ? r.real_u_bus : s == 1 ? r.real_i_dc : r.real_rpm);
            sig.sim.push_back(s == 0 ? r.sim_u_bus : s == 1 ? r.sim_i_dc : r.sim_rpm);
        }
        if (const SignalSummary* b = out.grade.find(sig.signal)) {
            sig.graded = true;
            sig.annotation = "bias " + fmt_g(b->mean_error, 3, true) + " " + sig.unit + ", scatter " + fmt_g(b->spread, 3) +
                             ", " + (b->systematic ? "SYSTEMATIC" : "noise");
        }
        out.traces.push_back(std::move(sig));
    }
    return out;
}

}  // namespace aether

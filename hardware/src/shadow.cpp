#include "aether/shadow.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "aether/pyformat.hpp"

namespace aether {

double throttle_at(const Profile& profile, double t) {
    for (const auto& seg : profile) {
        if (t < seg.duration_s) return seg.throttle;
        t -= seg.duration_s;
    }
    return 0.0;
}

ShadowPrediction predict(const Powertrain& model, double duty, double rho) {
    ShadowPrediction p;
    if (duty <= 1e-4) {
        p.u_bus = model.pack->terminal_voltage(0.0);
        return p;
    }
    const Point pt = model.solve_loaded(duty, rho);
    p.u_bus = pt.u_dc;
    p.i_dc = pt.i_dc;
    p.rpm = pt.rpm;
    return p;
}

ShadowRun shadow_run(BenchInterface& bench, Powertrain& model, const Profile& profile,
                     const ShadowOptions& o) {
    if (o.dt == 0.0) throw std::invalid_argument("dt must not be 0");
    double total = 0.0;
    for (const auto& seg : profile) total += seg.duration_s;
    ShadowRun run;
    run.reason = "done";
    double thr = 0.0;
    try {
        const long n_ticks = static_cast<long>(std::nearbyint(total / o.dt));
        for (long k = 0; k < n_ticks; ++k) {
            const double t = static_cast<double>(k) * o.dt;
            if (o.should_stop && o.should_stop()) {
                run.stopped = true;
                run.reason = "stopped by the user at t=" + fmt_f(t, 1) + " s";
                break;
            }
            const double want = throttle_at(profile, t);
            thr = want > thr ? std::min(want, thr + o.max_step) : want;      // slew limit, up only
            bench.command_duty(thr, o.u_bus);
            if (o.wait) o.wait(o.dt);
            const Telemetry real = bench.read_telemetry();
            const ShadowPrediction sim = predict(model, thr * o.duty_gain);
            if (o.drain) model.pack->discharge(sim.i_dc, o.dt);
            ShadowRow row;
            row.t = t;
            row.throttle = thr;
            row.real_u_bus = real.u_bus;
            row.sim_u_bus = sim.u_bus;
            row.real_i_dc = real.i_dc;
            row.sim_i_dc = sim.i_dc;
            row.real_rpm = real.rpm;
            row.sim_rpm = sim.rpm;
            run.rows.push_back(row);
            if (real.status != 0) {
                run.reason = "bench fault flag " + std::to_string(real.status) + " at t=" + fmt_f(t, 1) + " s";
                break;
            }
            if (real.i_dc > o.i_limit) {
                run.reason = "over-current " + fmt_f(real.i_dc, 1) + " A > " + fmt_repr(o.i_limit) +
                             " A at t=" + fmt_f(t, 1) + " s";
                break;
            }
        }
    } catch (...) {
        bench.command_duty(0.0, o.u_bus);       // whatever happened, stop the motor
        throw;
    }
    bench.command_duty(0.0, o.u_bus);
    return run;
}

Summary grade(const std::vector<ShadowRow>& rows, const std::map<std::string, double>& tolerances_in) {
    std::map<std::string, double> tolerances = tolerances_in;
    if (tolerances.empty()) tolerances = {{"u_bus", 0.02}, {"i_dc", 0.08}, {"rpm", 0.05}};
    std::vector<ValidationRow> vrows;
    for (const auto& r : rows) {
        if (r.throttle <= 1e-4) continue;
        const double real[3] = {r.real_u_bus, r.real_i_dc, r.real_rpm};
        const double sim[3] = {r.sim_u_bus, r.sim_i_dc, r.sim_rpm};
        for (int s = 0; s < 3; ++s) {
            const auto it = tolerances.find(SHADOW_SIGNALS[s]);
            const double rel = it == tolerances.end() ? 0.05 : it->second;
            const double p = sim[s], m = real[s];
            const double tol = std::fabs(p) * rel;
            ValidationRow v;
            v.point = "t=" + fmt_f(r.t, 1);
            v.signal = SHADOW_SIGNALS[s];
            v.error = m - p;
            v.verdict = std::fabs(m - p) <= tol ? "PASS" : "FAIL";
            vrows.push_back(v);
        }
    }
    return summary(vrows);
}

}  // namespace aether

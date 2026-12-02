"""Shadow run: the program drives the ESC, the model runs alongside, compare.

On a drone the ESC's throttle comes from the RC receiver via the flight
controller. On the bench that wire is unplugged and the bench controller
(behind BenchInterface) generates the throttle instead. So "override the
remote" here means: this function is the pilot.

Every tick:
    1. throttle from the profile -> bench          REAL motor responds
    2. same throttle, same supply -> Powertrain     MODEL predicts
    3. both rows logged side by side

Then grade() splits the error per signal into BIAS (a model parameter is
wrong) and SCATTER (noise, or the rig is not settling), with the same
summary() the SPEC-1 point comparison uses.

SAFETY: bench only. Motor clamped, NO propeller, fan or brake load, under
60 V DC. Never point this at a flight controller of a vehicle that can move.
The run aborts to throttle 0 on a fault flag, on over-current, and on any
exception, and the throttle is slew-limited so a profile typo cannot step
straight to full power.

# simplification: QUASI-STATIC. The model gives the settled point for each
# throttle. Valid when the tick (default 0.5 s) is longer than the motor's
# spin-up time; during a fast step the real rpm lags and shows up as scatter.
"""

import time

from aether.analysis.validate import summary

SIGNALS = ("u_bus", "i_dc", "rpm")


def throttle_at(profile, t):
    """profile: [(duration_s, throttle 0..1), ...]. Held flat within a segment."""
    for dur, thr in profile:
        if t < dur:
            return thr
        t -= dur
    return 0.0


def predict(model, duty, rho=1.225):
    """Model row for one throttle. Throttle 0 is a parked motor, not a solve."""
    if duty <= 1e-4:
        return {"u_bus": model.pack.terminal_voltage(0.0), "i_dc": 0.0, "rpm": 0.0}
    p = model.solve_loaded(duty, rho)
    return {"u_bus": p["u_dc"], "i_dc": p["i_dc"], "rpm": p["rpm"]}


def shadow_run(bench, model, profile, dt=0.5, u_bus=24.0, i_limit=30.0,
               max_step=0.1, duty_gain=1.0, drain=False, sleep=time.sleep):
    """Drive the bench through `profile`, predict every tick, return (rows, reason).

    duty_gain: calibration knob for the ESC's throttle-to-duty map. 1.0 means
        the ESC passes the throttle straight through as PWM duty. Fit it from
        a no-load run (rpm vs throttle) before trusting anything else.
    drain: discharge the model pack each tick (config B, running on a pack).
    sleep: real-time pacing. Pass None for the in-process VirtualBench.
    """
    total = sum(d for d, _ in profile)
    rows, reason, thr = [], "done", 0.0
    try:
        for k in range(int(round(total / dt))):
            t = k * dt
            want = throttle_at(profile, t)
            thr = min(want, thr + max_step) if want > thr else want   # slew limit, up only
            bench.command_duty(thr, u_bus=u_bus)
            if sleep:
                sleep(dt)
            real = bench.read_telemetry()
            sim = predict(model, thr * duty_gain)
            if drain:
                model.pack.discharge(sim["i_dc"], dt)
            row = {"t": t, "throttle": thr}
            for s in SIGNALS:
                row["real_" + s], row["sim_" + s] = real[s], sim[s]
            rows.append(row)
            if real.get("status", 0) != 0:
                reason = f"bench fault flag {real['status']} at t={t:.1f} s"
                break
            if real["i_dc"] > i_limit:
                reason = f"over-current {real['i_dc']:.1f} A > {i_limit} A at t={t:.1f} s"
                break
    finally:
        bench.command_duty(0.0, u_bus=u_bus)     # whatever happened, stop the motor
    return rows, reason


def grade(rows, tolerances=None):
    """Bias vs scatter per signal. tolerances: {signal: relative}, e.g. {"i_dc": 0.05}.

    Parked samples (throttle 0) are left out: 0 A predicted vs 0 A measured
    would flatter the score.
    """
    tolerances = tolerances or {"u_bus": 0.02, "i_dc": 0.08, "rpm": 0.05}
    vrows = []
    for r in rows:
        if r["throttle"] <= 1e-4:
            continue
        for s in SIGNALS:
            p, m = r["sim_" + s], r["real_" + s]
            tol = abs(p) * tolerances.get(s, 0.05)
            vrows.append({"point": f"t={r['t']:.1f}", "signal": s, "error": m - p,
                          "verdict": "PASS" if abs(m - p) <= tol else "FAIL"})
    return summary(vrows)


if __name__ == "__main__":
    # self-check: virtual bench vs the nominal model, no real hardware
    from aether.analysis.bench_sil_demo import make_nominal_powertrain
    from aether.hardware import VirtualBench
    from aether.model.supply import Supply
    b = VirtualBench()
    b.connect()
    model = make_nominal_powertrain()
    model.pack = Supply(24.0, r_source=0.065)     # config A: same 24 V source as the bench
    rows, why = shadow_run(b, model, [(2, 0.3), (2, 0.6), (1, 0.0)], sleep=None)
    assert why == "done" and rows[-1]["real_rpm"] == 0.0
    print(grade(rows)["by_signal"])

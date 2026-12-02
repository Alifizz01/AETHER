// Shadow run: the program drives the ESC throttle, the model runs alongside, compare.
// Port of aether/hardware/shadow.py.
//
// Every tick:  throttle from the profile -> bench (REAL motor responds)
//              same throttle, same supply -> Powertrain (MODEL predicts)
//              both rows logged side by side
// grade() then splits the error per signal into BIAS (a model parameter is wrong) and SCATTER
// (noise, or the rig is not settling).
//
// SAFETY: bench only. Motor clamped, NO propeller, fan or brake load, under 60 V DC. The run aborts
// to throttle 0 on a fault flag, on over-current and on any exception, and the throttle is
// slew-limited so a profile typo cannot step straight to full power.
//
// simplification: QUASI-STATIC. The model gives the settled point for each throttle. Valid when
// the tick (default 0.5 s) is longer than the motor's spin-up time; during a fast step the real
// rpm lags and shows up as scatter.
//
// NO SLEEP here. Python waits `sleep(dt)` between command and read for real-time pacing. This
// function never blocks: the caller passes ShadowOptions::wait, called as wait(dt) at that point
// of every tick. Leave it empty for the in-process VirtualBench (Python: sleep=None); give it a
// real sleep, or a function that pumps the Qt event loop, for a real rig.
#pragma once

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "aether/interface.hpp"
#include "aether/powertrain.hpp"
#include "aether/summary.hpp"

namespace aether {

// the three signals compared, in the order of the rows
inline constexpr const char* SHADOW_SIGNALS[3] = {"u_bus", "i_dc", "rpm"};

// one segment of a throttle profile: Python (duration_s, throttle)
struct ProfileSegment {
    double duration_s;     // s
    double throttle;       // 0..1, held flat within the segment
};
using Profile = std::vector<ProfileSegment>;

// Throttle at time t (s). After the last segment: 0.0.
double throttle_at(const Profile& profile, double t);

// The model's row for one throttle: bus voltage (V), DC current (A), shaft speed (rpm).
struct ShadowPrediction {
    double u_bus = 0.0;
    double i_dc = 0.0;
    double rpm = 0.0;
};
// Throttle 0 (<= 1e-4) is a parked motor: open-circuit bus voltage, no current, no speed, no solve.
// Otherwise Powertrain::solve_loaded(duty, rho). Throws what solve_loaded throws.
ShadowPrediction predict(const Powertrain& model, double duty, double rho = RHO_SEA_LEVEL);

// One logged tick (the dict of a Python row).
struct ShadowRow {
    double t = 0.0;            // s, k * dt
    double throttle = 0.0;     // 0..1 after the slew limit
    double real_u_bus = 0.0, sim_u_bus = 0.0;   // V
    double real_i_dc = 0.0, sim_i_dc = 0.0;     // A
    double real_rpm = 0.0, sim_rpm = 0.0;       // rpm
};

struct ShadowOptions {
    double dt = 0.5;           // s per tick
    double u_bus = 24.0;       // V told to the bench
    double i_limit = 30.0;     // A, a measured current above this stops the run
    double max_step = 0.1;     // largest throttle increase per tick (down is not limited)
    // calibration knob for the ESC's throttle-to-duty map. 1.0 means the ESC passes the throttle
    // straight through as PWM duty. Fit it from a no-load run (rpm vs throttle) first.
    double duty_gain = 1.0;
    bool drain = false;        // discharge the model's pack each tick (config B, running on a pack)
    std::function<void(double)> wait;   // real-time pacing, see the header comment. empty = none
    // Asked once per tick before the throttle is commanded. true ends the run through the normal exit
    // (throttle 0, rows so far returned, ShadowRun::stopped set). empty = never stop.
    std::function<bool()> should_stop;
};

struct ShadowRun {
    std::vector<ShadowRow> rows;
    // "done", "bench fault flag <n> at t=<t> s", "over-current <i> A > <limit> A at t=<t> s" or
    // "stopped by the user at t=<t> s" (should_stop returned true; t is the tick that did not run)
    std::string reason;
    bool stopped = false;      // true when should_stop ended the run
};

// Drive the bench through `profile`, predict every tick. The model's pack is a pointer inside
// Powertrain: set model.pack to a Supply for config A. Every exit path, an exception included,
// commands throttle 0 before it leaves. Throws std::invalid_argument for dt == 0, and whatever
// the bench or the model throw.
ShadowRun shadow_run(BenchInterface& bench, Powertrain& model, const Profile& profile,
                     const ShadowOptions& options = ShadowOptions());

// Bias versus scatter per signal. tolerances: {signal: relative}, e.g. {{"i_dc", 0.05}}; empty
// means the defaults u_bus 0.02, i_dc 0.08, rpm 0.05, a signal missing from a non-empty map gets
// 0.05. Parked samples (throttle <= 1e-4) are left out: 0 A predicted against 0 A measured
// would flatter the score. Row points are named "t=<t>" with one decimal.
Summary grade(const std::vector<ShadowRow>& rows, const std::map<std::string, double>& tolerances = {});

}  // namespace aether

// The compute part of the two bench demo scripts. Ports of
//     aether/analysis/bench_sil_demo.py   make_nominal_powertrain, run_bench_campaign, and what main() computes
//     aether/analysis/shadow_demo.py      what main() computes
// No sockets, no files, no printing, no plotting. The caller owns the bench (BenchInterface): connect
// it before, disconnect it after. A real-time pause between command and read is the caller's
// ShadowOptions::wait, never a sleep in here.
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "aether/figures.hpp"          // PowertrainRig
#include "aether/interface.hpp"
#include "aether/shadow.hpp"
#include "aether/validate.hpp"

namespace aether {

// bench_sil_demo.make_nominal_powertrain: the nominal model the bench is compared against.
// 6S2P NMC pack (3 Ah, 20 mohm, 4.2 V to 3.0 V, 35 A cells, 10 mohm wiring), ESC 45 A / 30 V /
// 5 mohm, motor k_e 0.0106 / 60 mohm / 0.8 A / 7 pole pairs / 35 A / 26 V, 10x4.5 propeller with
// c_t 0.10 and c_q 0.0075.
std::unique_ptr<PowertrainRig> make_nominal_powertrain();

// ------------------------------------------------------------------ SPEC-1 against a bench
// One scenario point as the bench measured it.
struct BenchMeasurement {
    std::string id;         // "P1"
    double duty = 0.0;      // commanded, 0..1
    double u_bus = 0.0;     // V
    double i_dc = 0.0;      // A
    double p_dc = 0.0;      // W, u_bus * i_dc
    double rpm = 0.0;       // rpm
    double temp_c = 0.0;    // degC
    int status = 0;         // 0 ok, 1 open circuit, 2 injected fault
};

// What the model predicts for one scenario point (the frozen payload of the Python demo).
struct BenchPrediction {
    std::string id;
    double duty = 0.0;      // 0..1
    double i_dc = 0.0;      // A
    double rpm = 0.0;       // rpm
    double u_bus = 0.0;     // V, the model's u_dc
    double temp_c = 25.0;   // degC, a fixed 25.0 in the Python demo (the model does not predict it)
    double p_dc = 0.0;      // W, i_dc * u_bus
};

// Step the bench through every scenario point of the spec at 24.0 V, one command_and_read each.
std::vector<BenchMeasurement> run_bench_campaign(BenchInterface& bench, const Spec& spec);

struct BenchSilResult {
    std::vector<BenchMeasurement> measurements;     // one per scenario point
    std::vector<BenchPrediction> predictions;       // the same points, from the nominal model
    std::vector<ValidationRow> rows;                // compare() of the two, for `config`
    Summary summary;                                // bias versus scatter per signal
    std::string report;                             // format_report(), plain text
};

// Run the campaign, predict the same points with make_nominal_powertrain() (solve_loaded at each
// duty), compare for `config` ("B" like the Python demo, or "A") and summarise. The prediction is
// frozen in memory under the fingerprint "nominal_sil_v1" as in Python. Throws what the bench or
// the model throw.
BenchSilResult bench_sil_demo(BenchInterface& bench, const Spec& spec, const std::string& config = "B");

// ------------------------------------------------------------------ shadow demo
// shadow_demo.PROFILE: a staircase up and down, exposes thermal drift between the two passes.
Profile shadow_demo_profile();

// One of the three plots under the throttle plot.
struct ShadowDemoSignal {
    std::string signal;             // "u_bus", "i_dc", "rpm"
    std::string unit;               // "V", "A", "rpm"
    std::string y_label;            // "i_dc [A]"
    std::vector<double> real;       // y, measured by the bench, in `unit`, one value per row
    std::vector<double> sim;        // y, predicted by AETHER, in `unit`
    bool graded = false;            // false if the grade has no entry for this signal
    std::string annotation;         // "bias +0.151 A, scatter 0.0136, SYSTEMATIC" (empty if not graded)
};

struct ShadowDemoResult {
    std::vector<double> t_s;                // x of every plot, s
    std::vector<double> throttle;           // y of the top plot, 0..1 (step plot, "post")
    std::vector<ShadowDemoSignal> traces;  // u_bus, i_dc, rpm
    ShadowRun run;                          // the rows and the reason the run ended
    Summary grade;                          // bias versus scatter per signal
};

// Play the staircase into the bench, model alongside, grade. The model runs on a lab supply
// (config A): Supply(u_bus, r_source), r_source being supply plus leads plus connectors, which you
// should measure. wait is the real-time pacing, see ShadowOptions::wait.
ShadowDemoResult shadow_demo(BenchInterface& bench, double u_bus = 24.0, double r_source = 0.065,
                             double i_limit = 30.0, std::function<void(double)> wait = nullptr);

}  // namespace aether

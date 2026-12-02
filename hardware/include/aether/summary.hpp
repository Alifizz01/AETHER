// Bias versus scatter per signal: validate.summary() of the Python code.
//
// LAYERING NOTE: in Python this lives in analysis/validate.py and hardware/shadow.py imports it.
// Here the hardware layer must not depend on the analysis layer, so summary() sits in the hardware
// library and validate.hpp (analysis) re-exports it. The code is the Python code.
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace aether {

// One checked (point, requirement) pair: a row of validate.compare() or of shadow grade().
// An empty optional is Python's None.
struct ValidationRow {
    std::string point;                 // "P1", or "t=2.0" in a shadow run
    std::string config;                // "A" or "B", empty in a shadow run
    std::string req;                   // "REQ-01", empty in a shadow run
    std::string signal;                // "i_dc", "rpm", ...
    std::optional<double> predicted;   // signal units
    std::optional<double> measured;    // signal units
    std::optional<double> error;       // measured - predicted, signal units
    std::optional<double> error_rel;   // (measured - predicted) / predicted, absent if predicted is 0
    std::optional<double> tolerance;   // absolute gate, signal units
    std::string verdict;               // PASS, FAIL, MISSING_POINT, MISSING_SIGNAL, NOT_PREDICTED
};

struct SignalSummary {
    std::string signal;
    int n = 0;                         // rows with an error value
    double mean_error = 0.0;           // signal units. the bias
    double spread = 0.0;               // signal units. population standard deviation of the errors
    double worst_error = 0.0;          // signal units, signed, largest |error|
    std::string worst_point;
    bool systematic = false;           // |mean_error| > bias_ratio * spread
    int n_fail = 0;
};

struct Summary {
    int n_rows = 0;
    int n_pass = 0;
    int n_fail = 0;
    int n_missing = 0;                 // verdict starts with MISSING or NOT_
    std::vector<SignalSummary> by_signal;   // sorted by signal name; signals without any error are left out
    std::string verdict;               // PASS only with no FAIL and nothing missing, else FAIL

    // nullptr if the signal has no entry
    const SignalSummary* find(const std::string& signal) const;
};

// Counts, worst case per signal, and bias versus scatter. A signal is systematic when the mean
// error is larger than the spread of the errors (bias_ratio is the factor).
Summary summary(const std::vector<ValidationRow>& rows, double bias_ratio = 1.0);

}  // namespace aether

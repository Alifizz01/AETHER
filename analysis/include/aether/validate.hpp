// Compare a frozen model prediction against measured bench data. Port of aether/analysis/validate.py.
//
// The order matters more than the code:
//     1. run the model over the scenario          -> predictions
//     2. freeze(), which refuses to overwrite     -> predicted_*.json
//     3. go to the bench, measure
//     4. compare()                                -> PASS / FAIL per signal per point
//     5. summary(), which separates BIAS from SCATTER
// Step 2 is the whole point: once predictions are on disk with a timestamp and a fingerprint of the
// model parameters, tuning a coefficient afterwards to make the numbers agree becomes visible.
//
// A failing requirement is not yet a defect. It becomes one when you can name the parameter that
// caused it: systematic bias means a parameter in the model is wrong, scatter means the
// measurement is noisy or the rig is not settling.
//
// Files are JSON. Python reads whatever dict the file holds; the structs below hold what this code
// uses (a spec may carry more keys, they are ignored).
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "aether/protocol.hpp"      // Json
#include "aether/summary.hpp"       // ValidationRow, Summary, summary()

namespace aether {

// ----------------------------------------------------------------------------- spec
struct Tolerance {
    std::string type;       // "absolute" (value in the signal's units) or "relative" (fraction of the prediction)
    double value = 0.0;
};

struct Requirement {
    std::string id;                         // "REQ-01"
    std::string signal;                     // "i_dc"
    std::string unit;                       // "A", empty if the spec has none
    Tolerance tolerance;
    std::vector<std::string> applies_to;    // configurations, "A" and/or "B"
    std::string justification;
    std::vector<std::string> falsifies;     // model parameters a failure can point at
    bool independent = true;                // spec key "independent", true when absent
};

struct ScenarioPoint {
    std::string id;         // "P1"
    double duty = 0.0;      // 0..1
};

struct Spec {
    std::string id;                             // _meta.id, "SPEC-1"
    std::string title;                          // _meta.title, empty if absent
    std::vector<std::string> configurations;    // names under setup.configurations, file order
    std::vector<ScenarioPoint> points;          // scenario.points, empty if absent
    std::vector<Requirement> requirements;
};

// Build a Spec from the parsed JSON. Needs _meta.id and requirements[] with id, signal,
// tolerance{type,value} and applies_to. Throws std::runtime_error naming the missing key.
Spec spec_from_json(const Json& spec);
// Read a spec JSON file (see aether/missions/spec_1.json for the shape). Throws std::runtime_error
// if the file cannot be opened or parsed.
Spec load_spec(const std::string& path);

// Only the requirements that apply to this configuration.
std::vector<Requirement> requirements_for(const Spec& spec, const std::string& config);

// Absolute tolerance in the signal's own units. Relative tolerances are taken against the
// PREDICTED value, not the measured one: using the measurement would let a bad measurement widen
// its own gate.
double tolerance_of(const Requirement& requirement, double predicted);

// ----------------------------------------------------------------------------- records
// One scenario point: an id and the numbers of its signals ("i_dc", "rpm", ...). Python uses a
// dict; entries that are not numbers are dropped, and a null prediction is the same as no entry.
struct Record {
    std::string id;
    std::map<std::string, double> values;
};

// ----------------------------------------------------------------------------- freeze
// FNV-1a, 64 bit, over the bytes of the text.
std::uint64_t fnv1a64(const std::string& text);

// The text the fingerprint is computed from: the parameters as json.dumps(sort_keys=True), which is
// byte for byte what the Python code hashes.
std::string canonical_text(const Json& parameters);

// 16 hex digits that identify the model parameters used to make the predictions. If this differs at
// compare time, the model changed after the freeze and the comparison is not a test any more.
// Same parameters give the same fingerprint, any changed parameter gives another one.
// simplification: fingerprints are not comparable with files frozen by the archived Python version, freeze again.
// (Python uses the first 12 hex digits of SHA-256 over the same text. FNV-1a is not a secure
// hash: it detects a changed parameter, not a forged one.)
std::string fingerprint(const Json& parameters);

// What freeze() writes and load_frozen() reads.
struct Frozen {
    std::string spec_id;
    std::string frozen_at;              // "2026-12-02T10:11:12+00:00" (UTC, seconds)
    std::string model_fingerprint;
    Json parameters;                    // the model parameters the fingerprint was made from
    std::vector<Record> predictions;
};

// Python FileExistsError.
struct FileExistsError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// Write predictions to disk BEFORE measuring. Refuses to overwrite (throws FileExistsError):
// re-freezing after seeing data is exactly the mistake this exists to prevent. force = true is the
// deliberate escape hatch. frozen_at empty means "now, UTC"; a test can pass a fixed text.
Frozen freeze(const std::vector<Record>& predictions, const Spec& spec, const Json& parameters,
              const std::string& path, bool force = false, const std::string& frozen_at = "");

// Read a file written by freeze() (the C++ one or the Python one). Throws std::runtime_error.
Frozen load_frozen(const std::string& path);

// ----------------------------------------------------------------------------- compare
// One row per (point, requirement). Missing data is reported, not skipped. Verdicts: PASS, FAIL,
// MISSING_POINT, MISSING_SIGNAL, NOT_PREDICTED.
// If `parameters` is given its fingerprint must equal frozen.model_fingerprint, otherwise this
// throws std::invalid_argument ("model changed since freeze ...").
// Python raises a TypeError for a measured value that is null; here such a value is not a number
// and counts as absent (MISSING_SIGNAL).
std::vector<ValidationRow> compare(const Frozen& frozen, const std::vector<Record>& measured, const Spec& spec,
                                   const std::string& config, const std::optional<Json>& parameters = std::nullopt);

// summary() lives in summary.hpp (hardware layer, see the note there) and is available here.

// Plain text report, the same text as Python: numbers use the "%.4g" style of Python's format(),
// fields are right-aligned. No trailing newline.
std::string format_report(const std::vector<ValidationRow>& rows, const Summary& summ, const Spec& spec,
                          const std::string& config);

}  // namespace aether

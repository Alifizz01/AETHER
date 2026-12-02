#include "aether/validate.hpp"

#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

#include "aether/pyformat.hpp"

namespace aether {

namespace {

std::string read_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + path);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

std::vector<std::string> string_list(const Json& j) {
    std::vector<std::string> out;
    for (const auto& e : j) out.push_back(e.get<std::string>());
    return out;
}

// the numeric entries of a dict, null and non-numbers dropped
Record record_from_json(const Json& j) {
    Record r;
    r.id = j.at("id").get<std::string>();
    for (auto it = j.begin(); it != j.end(); ++it)
        if (it.value().is_number()) r.values[it.key()] = it.value().get<double>();
    return r;
}

std::optional<double> lookup(const std::map<std::string, double>& m, const std::string& key) {
    const auto it = m.find(key);
    if (it == m.end()) return std::nullopt;
    return it->second;
}

std::string utc_now() {
    const std::time_t t = std::time(nullptr);
    const std::tm* tm = std::gmtime(&t);
    char buf[40];
    std::snprintf(buf, sizeof buf, "%04d-%02d-%02dT%02d:%02d:%02d+00:00", tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
                  tm->tm_hour, tm->tm_min, tm->tm_sec);
    return buf;
}

}  // namespace

// --------------------------------------------------------------------------- spec
Spec spec_from_json(const Json& j) {
    Spec s;
    try {
        s.id = j.at("_meta").at("id").get<std::string>();
        if (j.at("_meta").contains("title")) s.title = j.at("_meta").at("title").get<std::string>();
        if (j.contains("setup") && j.at("setup").contains("configurations"))
            for (auto it = j.at("setup").at("configurations").begin(); it != j.at("setup").at("configurations").end(); ++it)
                s.configurations.push_back(it.key());
        if (j.contains("scenario") && j.at("scenario").contains("points"))
            for (const auto& p : j.at("scenario").at("points")) s.points.push_back({p.at("id").get<std::string>(), p.at("duty").get<double>()});
        for (const auto& r : j.at("requirements")) {
            Requirement q;
            q.id = r.at("id").get<std::string>();
            q.signal = r.at("signal").get<std::string>();
            if (r.contains("unit")) q.unit = r.at("unit").get<std::string>();
            q.tolerance.type = r.at("tolerance").at("type").get<std::string>();
            q.tolerance.value = r.at("tolerance").at("value").get<double>();
            q.applies_to = string_list(r.at("applies_to"));
            if (r.contains("justification")) q.justification = r.at("justification").get<std::string>();
            if (r.contains("falsifies")) q.falsifies = string_list(r.at("falsifies"));
            if (r.contains("independent")) q.independent = r.at("independent").get<bool>();
            s.requirements.push_back(std::move(q));
        }
    } catch (const nlohmann::json::exception& e) {
        throw std::runtime_error(std::string("bad spec: ") + e.what());
    }
    return s;
}

Spec load_spec(const std::string& path) {
    try {
        return spec_from_json(Json::parse(read_file(path)));
    } catch (const nlohmann::json::exception& e) {
        throw std::runtime_error("cannot parse " + path + ": " + e.what());
    }
}

std::vector<Requirement> requirements_for(const Spec& spec, const std::string& config) {
    std::vector<Requirement> out;
    for (const auto& r : spec.requirements)
        for (const auto& c : r.applies_to)
            if (c == config) {
                out.push_back(r);
                break;
            }
    return out;
}

double tolerance_of(const Requirement& requirement, double predicted) {
    if (requirement.tolerance.type == "absolute") return std::fabs(requirement.tolerance.value);
    return std::fabs(predicted) * requirement.tolerance.value;
}

// --------------------------------------------------------------------------- freeze
std::uint64_t fnv1a64(const std::string& text) {
    std::uint64_t h = 14695981039346656037ULL;      // offset basis
    for (unsigned char c : text) {
        h ^= c;
        h *= 1099511628211ULL;                      // FNV prime
    }
    return h;
}

std::string canonical_text(const Json& parameters) { return json_dumps(parameters, -1, true); }

// simplification: fingerprints are not comparable with files frozen by the archived Python version, freeze again
std::string fingerprint(const Json& parameters) {
    char buf[17];
    std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(fnv1a64(canonical_text(parameters))));
    return buf;
}

Frozen freeze(const std::vector<Record>& predictions, const Spec& spec, const Json& parameters,
              const std::string& path, bool force, const std::string& frozen_at) {
    if (std::filesystem::exists(path) && !force)
        throw FileExistsError(std::filesystem::path(path).filename().string() +
                              " already exists. Re-freezing after a measurement turns a test into a curve fit. Pass "
                              "force=true only if no bench run has happened against it yet.");
    Frozen f;
    f.spec_id = spec.id;
    f.frozen_at = frozen_at.empty() ? utc_now() : frozen_at;
    f.model_fingerprint = fingerprint(parameters);
    f.parameters = parameters;
    f.predictions = predictions;

    Json preds = Json::array();
    for (const auto& p : predictions) {
        Json o = Json::object();
        o["id"] = p.id;
        for (const auto& kv : p.values) o[kv.first] = kv.second;
        preds.push_back(o);
    }
    Json payload = Json::object();
    payload["spec_id"] = f.spec_id;
    payload["frozen_at"] = f.frozen_at;
    payload["model_fingerprint"] = f.model_fingerprint;
    payload["parameters"] = parameters;
    payload["predictions"] = preds;
    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("cannot write " + path);
    out << json_dumps(payload, 2);
    return f;
}

Frozen load_frozen(const std::string& path) {
    try {
        const Json j = Json::parse(read_file(path));
        Frozen f;
        f.spec_id = j.at("spec_id").get<std::string>();
        f.frozen_at = j.at("frozen_at").get<std::string>();
        f.model_fingerprint = j.at("model_fingerprint").get<std::string>();
        f.parameters = j.at("parameters");
        for (const auto& p : j.at("predictions")) f.predictions.push_back(record_from_json(p));
        return f;
    } catch (const nlohmann::json::exception& e) {
        throw std::runtime_error("cannot read frozen file " + path + ": " + e.what());
    }
}

// --------------------------------------------------------------------------- compare
std::vector<ValidationRow> compare(const Frozen& frozen, const std::vector<Record>& measured, const Spec& spec,
                                   const std::string& config, const std::optional<Json>& parameters) {
    if (parameters) {
        const std::string now = fingerprint(*parameters);
        if (now != frozen.model_fingerprint)
            throw std::invalid_argument("model changed since freeze (" + frozen.model_fingerprint + " -> " + now +
                                        "). The comparison would not be a test. Re-run the prediction, or compare "
                                        "against the model as it was.");
    }

    std::map<std::string, const Record*> by_id;      // a later point with the same id wins, like the dict
    for (const auto& m : measured) by_id[m.id] = &m;
    const std::vector<Requirement> reqs = requirements_for(spec, config);
    std::vector<ValidationRow> rows;

    for (const auto& pred : frozen.predictions) {
        const auto found = by_id.find(pred.id);
        const Record* meas = found == by_id.end() ? nullptr : found->second;
        for (const auto& req : reqs) {
            const std::string& sig = req.signal;
            ValidationRow row;
            row.point = pred.id;
            row.config = config;
            row.req = req.id;
            row.signal = sig;
            row.predicted = lookup(pred.values, sig);

            if (!meas) {
                row.verdict = "MISSING_POINT";
            } else if (!meas->values.count(sig)) {
                row.verdict = "MISSING_SIGNAL";
            } else if (!row.predicted) {
                row.verdict = "NOT_PREDICTED";
            } else {
                const double p = *row.predicted, m = meas->values.at(sig);
                const double tol = tolerance_of(req, p);
                row.measured = m;
                row.error = m - p;
                row.tolerance = tol;
                if (p != 0.0) row.error_rel = (m - p) / p;
                row.verdict = std::fabs(m - p) <= tol ? "PASS" : "FAIL";
            }
            rows.push_back(std::move(row));
        }
    }
    return rows;
}

// --------------------------------------------------------------------------- report
std::string format_report(const std::vector<ValidationRow>& rows, const Summary& summ, const Spec& spec,
                          const std::string& config) {
    std::vector<std::string> lines;
    lines.push_back(spec.id + "  config " + config + "  ->  " + summ.verdict);
    lines.push_back(std::to_string(summ.n_pass) + " pass, " + std::to_string(summ.n_fail) + " fail, " +
                    std::to_string(summ.n_missing) + " missing, of " + std::to_string(summ.n_rows) + " checks");
    lines.push_back("");

    lines.push_back(pad_left("point", 6) + " " + pad_left("req", 7) + " " + pad_left("signal", 8) + " " +
                    pad_left("predicted", 11) + " " + pad_left("measured", 11) + " " + pad_left("error", 10) + " " +
                    pad_left("tol", 9) + "  verdict");
    auto num = [](const std::optional<double>& v, std::size_t width) {
        return pad_left(v ? fmt_g(*v, 4) : "-", width);
    };
    for (const auto& r : rows)
        lines.push_back(pad_left(r.point, 6) + " " + pad_left(r.req, 7) + " " + pad_left(r.signal, 8) + " " +
                        num(r.predicted, 11) + " " + num(r.measured, 11) + " " + num(r.error, 10) + " " +
                        num(r.tolerance, 9) + "  " + r.verdict);

    lines.push_back("");
    lines.push_back("per signal:");
    for (const auto& s : summ.by_signal) {
        const std::string kind = s.systematic ? "SYSTEMATIC BIAS" : "scatter";
        lines.push_back("  " + pad_left(s.signal, 8) + "  mean " + fmt_g(s.mean_error, 4, true) + "  spread " + fmt_g(s.spread, 4) +
                        "  worst " + fmt_g(s.worst_error, 4, true) + " at " + s.worst_point + "  " + std::to_string(s.n_fail) +
                        " fail  -> " + kind);
        if (s.systematic) {
            const Requirement* req = nullptr;
            for (const auto& q : spec.requirements)
                if (q.signal == s.signal) {
                    req = &q;
                    break;
                }
            if (req && !req->falsifies.empty()) {
                std::string joined;
                for (std::size_t i = 0; i < req->falsifies.size(); ++i) joined += (i ? ", " : "") + req->falsifies[i];
                lines.push_back("            same direction every point. suspects: " + joined);
            }
        }
    }
    std::string out;
    for (std::size_t i = 0; i < lines.size(); ++i) out += (i ? "\n" : "") + lines[i];
    return out;
}

}  // namespace aether

#include "aether/summary.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace aether {

namespace {

// math.fsum: exactly rounded sum (Shewchuk partials), what statistics.fmean uses
double fsum(const std::vector<double>& xs) {
    std::vector<double> partials;
    for (double x : xs) {
        std::size_t i = 0;
        for (double y : partials) {
            if (std::fabs(x) < std::fabs(y)) std::swap(x, y);
            const double hi = x + y;
            const double lo = y - (hi - x);
            if (lo != 0.0) partials[i++] = lo;
            x = hi;
        }
        partials.resize(i);
        partials.push_back(x);
    }
    // the final rounding step of math.fsum: add from the top, fix the last bit on a half-way case
    std::size_t n = partials.size();
    if (n == 0) return 0.0;
    double hi = partials[--n], lo = 0.0;
    while (n > 0) {
        const double x = hi;
        const double y = partials[--n];
        hi = x + y;
        lo = y - (hi - x);
        if (lo != 0.0) break;
    }
    if (n > 0 && ((lo < 0.0 && partials[n - 1] < 0.0) || (lo > 0.0 && partials[n - 1] > 0.0))) {
        const double y = lo * 2.0;
        const double x = hi + y;
        if (y == x - hi) hi = x;
    }
    return hi;
}

// statistics.pstdev. Python sums exact fractions, this is a two-pass sum with the correction
// term, which differs from it only in the last bits (and gives ~1e-17 where Python gives exactly
// 0 for identical errors).
double pstdev(const std::vector<double>& xs, double mean) {
    std::vector<double> sq, dev;
    for (double x : xs) {
        const double d = x - mean;
        dev.push_back(d);
        sq.push_back(d * d);
    }
    const double n = static_cast<double>(xs.size());
    const double s = fsum(dev);
    return std::sqrt(std::max(0.0, (fsum(sq) - s * s / n) / n));
}

bool starts_with(const std::string& s, const char* prefix) { return s.rfind(prefix, 0) == 0; }

}  // namespace

const SignalSummary* Summary::find(const std::string& signal) const {
    for (const auto& s : by_signal)
        if (s.signal == signal) return &s;
    return nullptr;
}

Summary summary(const std::vector<ValidationRow>& rows, double bias_ratio) {
    Summary out;
    out.n_rows = static_cast<int>(rows.size());
    for (const auto& r : rows) {
        if (r.verdict == "PASS") ++out.n_pass;
        if (r.verdict == "FAIL") ++out.n_fail;
        if (starts_with(r.verdict, "MISSING") || starts_with(r.verdict, "NOT_")) ++out.n_missing;
    }

    std::set<std::string> signals;
    for (const auto& r : rows) signals.insert(r.signal);
    for (const auto& sig : signals) {
        std::vector<const ValidationRow*> rows_for;
        std::vector<double> errs;
        for (const auto& r : rows)
            if (r.signal == sig && r.error) {
                rows_for.push_back(&r);
                errs.push_back(*r.error);
            }
        if (errs.empty()) continue;
        SignalSummary s;
        s.signal = sig;
        s.n = static_cast<int>(errs.size());
        s.mean_error = fsum(errs) / static_cast<double>(errs.size());
        s.spread = errs.size() > 1 ? pstdev(errs, s.mean_error) : 0.0;
        const ValidationRow* worst = rows_for.front();      // max() keeps the first of equal values
        for (const auto* r : rows_for)
            if (std::fabs(*r->error) > std::fabs(*worst->error)) worst = r;
        s.worst_error = *worst->error;
        s.worst_point = worst->point;
        s.systematic = std::fabs(s.mean_error) > bias_ratio * s.spread;
        for (const auto* r : rows_for)
            if (r->verdict == "FAIL") ++s.n_fail;
        out.by_signal.push_back(s);
    }
    out.verdict = (out.n_fail == 0 && out.n_missing == 0) ? "PASS" : "FAIL";
    return out;
}

}  // namespace aether

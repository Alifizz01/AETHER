#include "aether/numeric.hpp"

#include <cmath>
#include <cstddef>

namespace aether {

double interp(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
    const std::size_t n = xp.size();
    if (std::isnan(x)) return x;
    if (x > xp[n - 1]) return fp[n - 1];
    if (x < xp[0]) return fp[0];

    // binary search for the last j with xp[j] <= x
    std::size_t lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (xp[mid] <= x) lo = mid; else hi = mid;
    }
    std::size_t j = (xp[hi] <= x) ? hi : lo;

    if (j == n - 1) return fp[n - 1];
    if (xp[j] == x) return fp[j];

    // same formula and same NaN fall-backs as numpy's compiled interp
    const double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    double res = slope * (x - xp[j]) + fp[j];
    if (std::isnan(res)) {
        res = slope * (x - xp[j + 1]) + fp[j + 1];
        if (std::isnan(res) && fp[j] == fp[j + 1]) res = fp[j];
    }
    return res;
}

bool strictly_increasing(const std::vector<double>& v) {
    for (std::size_t i = 0; i + 1 < v.size(); ++i)
        if (!((v[i + 1] - v[i]) > 0.0)) return false;
    return true;
}

}  // namespace aether

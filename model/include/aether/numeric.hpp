// Small numeric helpers: what the Python model gets from NumPy.
// Only np.interp and np.all(np.diff(x) > 0) are used by aether/model, so only they live here.
#pragma once

#include <vector>

namespace aether {

// math.pi of CPython (the same double as M_PI, without relying on a non-standard macro)
inline constexpr double PI = 3.141592653589793;

// Port of np.interp(x, xp, fp) for a scalar x: linear between the points, CLAMPED to fp[0] and
// fp[last] outside the table (no extrapolation). xp must be strictly increasing and the same
// length as fp (not checked here, Cell_advanced checks it at construction).
double interp(double x, const std::vector<double>& xp, const std::vector<double>& fp);

// np.all(np.diff(v) > 0). True for fewer than two points, like NumPy.
bool strictly_increasing(const std::vector<double>& v);

}  // namespace aether

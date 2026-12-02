// Python-compatible number formatting, so the C++ port prints the same text the Python prints.
//
// Python's f-strings round the EXACT binary value of a double (half to even) and are locale
// independent. printf and iostreams are neither guaranteed, so these helpers use std::to_chars,
// which is exact and locale independent. Every function here is checked against Python output in
// tests/golden/hardware.json (section "pyformat").
#pragma once

#include <cstddef>
#include <string>

namespace aether {

// repr(float): shortest text that reads back to the same double. "1e-05", "100.0", "nan", "inf".
std::string fmt_repr(double x);

// format(x, ".<precision>f"), with plus = true format(x, "+.<precision>f").
std::string fmt_f(double x, int precision, bool plus = false);

// format(x, ".<precision>g"), with plus = true format(x, "+.<precision>g").
// Trailing zeros are removed, like Python (no '#' flag).
std::string fmt_g(double x, int precision, bool plus = false);

// f"{s:>width}": pad on the left with spaces. Width is counted in UTF-8 code points.
std::string pad_left(const std::string& s, std::size_t width);

// round(x, ndigits) for ndigits >= 0: the correctly rounded decimal, ties to even on the exact
// binary value, read back as a double. nan and inf pass through.
double round_digits(double x, int ndigits);

}  // namespace aether

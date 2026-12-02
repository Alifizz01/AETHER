#include "aether/pyformat.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <stdexcept>
#include <string>

namespace aether {

namespace {

constexpr int MAX_PRECISION = 100;    // 309 integer digits + 100 decimals still fit the buffers below

void check_precision(int precision) {
    if (precision < 0 || precision > MAX_PRECISION) throw std::invalid_argument("precision out of range");
}

std::string nonfinite(double x, bool plus) {
    if (std::isnan(x)) return plus ? "+nan" : "nan";
    if (x > 0) return plus ? "+inf" : "inf";
    return "-inf";
}

// to_chars into a string. fmt/precision < 0 means the shortest round-trip form.
std::string chars(double x, std::chars_format fmt, int precision) {
    char buf[512];
    std::to_chars_result r = precision < 0 ? std::to_chars(buf, buf + sizeof buf, x, fmt)
                                           : std::to_chars(buf, buf + sizeof buf, x, fmt, precision);
    if (r.ec != std::errc()) throw std::runtime_error("to_chars failed");
    return std::string(buf, r.ptr);
}

// "1.2300" -> "1.23", "5.000" -> "5", "100" stays "100"
std::string strip_zeros(std::string s) {
    if (s.find('.') == std::string::npos) return s;
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    return s;
}

}  // namespace

std::string fmt_repr(double x) {
    if (!std::isfinite(x)) return nonfinite(x, false);
    if (x == 0.0) return std::signbit(x) ? "-0.0" : "0.0";
    std::string sci = chars(x, std::chars_format::scientific, -1);     // "-1.2345e-05"
    std::string sign;
    if (sci[0] == '-') {
        sign = "-";
        sci.erase(0, 1);
    }
    const std::size_t epos = sci.find('e');
    const int exp10 = std::stoi(sci.substr(epos + 1));
    std::string digits = sci.substr(0, epos);
    digits.erase(std::remove(digits.begin(), digits.end(), '.'), digits.end());
    const int decpt = exp10 + 1;                 // position of the decimal point in front of the digits
    const int nd = static_cast<int>(digits.size());
    // CPython float_repr_style 'short': exponent form when decpt <= -4 or decpt > 16
    if (decpt <= -4 || decpt > 16) {
        std::string out = sign + digits.substr(0, 1);
        if (nd > 1) out += "." + digits.substr(1);
        const int e = decpt - 1;
        const std::string ea = std::to_string(e < 0 ? -e : e);
        out += std::string("e") + (e < 0 ? "-" : "+") + (ea.size() < 2 ? "0" : "") + ea;
        return out;
    }
    if (decpt <= 0) return sign + "0." + std::string(static_cast<std::size_t>(-decpt), '0') + digits;
    if (decpt >= nd) return sign + digits + std::string(static_cast<std::size_t>(decpt - nd), '0') + ".0";
    return sign + digits.substr(0, static_cast<std::size_t>(decpt)) + "." + digits.substr(static_cast<std::size_t>(decpt));
}

std::string fmt_f(double x, int precision, bool plus) {
    check_precision(precision);
    if (!std::isfinite(x)) return nonfinite(x, plus);
    std::string out = chars(x, std::chars_format::fixed, precision);
    if (plus && out[0] != '-') out = "+" + out;
    return out;
}

std::string fmt_g(double x, int precision, bool plus) {
    if (precision == 0) precision = 1;
    check_precision(precision);
    if (!std::isfinite(x)) return nonfinite(x, plus);
    std::string out;
    if (x == 0.0) {
        out = std::signbit(x) ? "-0" : "0";
    } else {
        // the exponent AFTER rounding to `precision` significant digits decides fixed or exponent form
        const std::string sci = chars(x, std::chars_format::scientific, precision - 1);
        const std::size_t epos = sci.find('e');
        const int exp10 = std::stoi(sci.substr(epos + 1));
        if (exp10 >= -4 && exp10 < precision) {
            out = strip_zeros(chars(x, std::chars_format::fixed, precision - 1 - exp10));
        } else {
            out = strip_zeros(sci.substr(0, epos)) + sci.substr(epos);
        }
    }
    if (plus && out[0] != '-') out = "+" + out;
    return out;
}

std::string pad_left(const std::string& s, std::size_t width) {
    std::size_t points = 0;
    for (unsigned char c : s)
        if ((c & 0xC0) != 0x80) ++points;
    return points >= width ? s : std::string(width - points, ' ') + s;
}

double round_digits(double x, int ndigits) {
    check_precision(ndigits);
    if (!std::isfinite(x)) return x;
    const std::string s = chars(x, std::chars_format::fixed, ndigits);
    double out = 0.0;
    const auto r = std::from_chars(s.data(), s.data() + s.size(), out);
    if (r.ec != std::errc()) throw std::runtime_error("from_chars failed");
    return out;
}

}  // namespace aether

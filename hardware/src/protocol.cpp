#include "aether/protocol.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "aether/pyformat.hpp"

namespace aether {

namespace {

// ---------------------------------------------------------------- text helpers
// str.strip() on an ASCII string: space, \t \n \v \f \r and the control bytes 0x1c..0x1f
bool py_space(unsigned char c) { return c == ' ' || (c >= 0x09 && c <= 0x0d) || (c >= 0x1c && c <= 0x1f); }

std::string py_strip(const std::string& s) {
    std::size_t a = 0, b = s.size();
    while (a < b && py_space(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && py_space(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

// raw_bytes.decode("ascii").strip()
std::string ascii_text(const std::string& raw) {
    for (unsigned char c : raw)
        if (c > 127) throw ProtocolError("frame contains a non-ASCII byte");
    return py_strip(raw);
}

// A tiny matcher for the fixed frame layouts: literal prefixes and runs of allowed characters.
struct Scanner {
    const std::string& s;
    std::size_t pos = 0;

    bool literal(const char* lit) {
        const std::size_t n = std::char_traits<char>::length(lit);
        if (s.compare(pos, n, lit) != 0) return false;
        pos += n;
        return true;
    }
    // greedy run of at least one character from `allowed` (like [..]+), empty string if none
    std::string run(const char* allowed) {
        const std::size_t start = pos;
        while (pos < s.size() && s[pos] != '\0' && std::strchr(allowed, s[pos]) != nullptr) ++pos;
        return s.substr(start, pos - start);
    }
    bool at_end() const { return pos == s.size(); }
};

// float(text) for a text that already matched [0-9.-]+. Python accepts  -?(digits[.digits]|.digits)
// here and rejects everything else ("1.2.3", "5-", "-", ".").
double to_float(const std::string& text, const std::string& frame) {
    std::size_t i = 0;
    if (i < text.size() && text[i] == '-') ++i;
    std::size_t int_digits = 0, frac_digits = 0;
    while (i < text.size() && text[i] >= '0' && text[i] <= '9') { ++i; ++int_digits; }
    if (i < text.size() && text[i] == '.') {
        ++i;
        while (i < text.size() && text[i] >= '0' && text[i] <= '9') { ++i; ++frac_digits; }
    }
    if (i != text.size() || int_digits + frac_digits == 0)
        throw ProtocolError("Malformed number '" + text + "' in frame: '" + frame + "'");
    double v = 0.0;
    const auto r = std::from_chars(text.data(), text.data() + text.size(), v);
    if (r.ec == std::errc::result_out_of_range) {
        // Python gives inf for a digit string past 1.8e308 and 0.0 for one too small to represent
        const bool negative = text[0] == '-';
        const std::size_t dot = text.find('.');
        std::string int_part = text.substr(negative ? 1 : 0, dot == std::string::npos ? std::string::npos : dot - (negative ? 1 : 0));
        int_part.erase(0, std::min(int_part.find_first_not_of('0'), int_part.size()));
        if (int_part.size() >= 309) return negative ? -INFINITY : INFINITY;
        return negative ? -0.0 : 0.0;
    }
    if (r.ec != std::errc()) throw ProtocolError("Malformed number '" + text + "' in frame: '" + frame + "'");
    return v;
}

// ---------------------------------------------------------------- JSON text
void put_string(std::string& out, const std::string& s) {
    static const char* hex = "0123456789abcdef";
    auto u_escape = [&](unsigned cp) {
        out += "\\u";
        for (int shift = 12; shift >= 0; shift -= 4) out += hex[(cp >> shift) & 0xF];
    };
    out += '"';
    for (std::size_t i = 0; i < s.size();) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        unsigned cp = c;
        std::size_t len = 1;
        if (c >= 0xF0) { len = 4; cp = c & 0x07; }
        else if (c >= 0xE0) { len = 3; cp = c & 0x0F; }
        else if (c >= 0xC0) { len = 2; cp = c & 0x1F; }
        if (c >= 0x80 && (c < 0xC0 || i + len > s.size())) throw std::invalid_argument("invalid UTF-8 in a JSON string");
        for (std::size_t k = 1; k < len; ++k) cp = (cp << 6) | (static_cast<unsigned char>(s[i + k]) & 0x3F);
        i += len;
        switch (cp) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            default:
                if (cp >= 0x20 && cp <= 0x7e) {
                    out += static_cast<char>(cp);
                } else if (cp < 0x10000) {
                    u_escape(cp);
                } else {                              // outside the BMP: a surrogate pair, like Python
                    cp -= 0x10000;
                    u_escape(0xD800 | (cp >> 10));
                    u_escape(0xDC00 | (cp & 0x3FF));
                }
        }
    }
    out += '"';
}

void dump(std::string& out, const Json& v, int indent, bool sort_keys, int level) {
    const bool pretty = indent >= 0;
    auto newline = [&](int lvl) {
        if (pretty) { out += '\n'; out.append(static_cast<std::size_t>(indent * lvl), ' '); }
    };
    switch (v.type()) {
        case Json::value_t::null: out += "null"; break;
        case Json::value_t::boolean: out += v.get<bool>() ? "true" : "false"; break;
        case Json::value_t::number_integer: out += std::to_string(v.get<std::int64_t>()); break;
        case Json::value_t::number_unsigned: out += std::to_string(v.get<std::uint64_t>()); break;
        case Json::value_t::number_float: {
            const double d = v.get<double>();
            if (std::isnan(d)) out += "NaN";
            else if (std::isinf(d)) out += d > 0 ? "Infinity" : "-Infinity";
            else out += fmt_repr(d);
            break;
        }
        case Json::value_t::string: put_string(out, v.get<std::string>()); break;
        case Json::value_t::array: {
            if (v.empty()) { out += "[]"; break; }
            out += '[';
            bool first = true;
            for (const auto& e : v) {
                if (!first) out += pretty ? "," : ", ";
                first = false;
                newline(level + 1);
                dump(out, e, indent, sort_keys, level + 1);
            }
            newline(level);
            out += ']';
            break;
        }
        case Json::value_t::object: {
            if (v.empty()) { out += "{}"; break; }
            std::vector<std::pair<std::string, const Json*>> kvs;
            for (auto it = v.begin(); it != v.end(); ++it) kvs.emplace_back(it.key(), &it.value());
            if (sort_keys) std::sort(kvs.begin(), kvs.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            out += '{';
            bool first = true;
            for (const auto& kv : kvs) {
                if (!first) out += pretty ? "," : ", ";
                first = false;
                newline(level + 1);
                put_string(out, kv.first);
                out += ": ";
                dump(out, *kv.second, indent, sort_keys, level + 1);
            }
            newline(level);
            out += '}';
            break;
        }
        default: throw std::invalid_argument("cannot serialize this JSON value");
    }
}

}  // namespace

// ------------------------------------------------------------------ ASCII codec
std::string encode_ascii_command(double duty, double u_bus) {
    if (!(0.0 <= duty && duty <= 1.0)) throw ProtocolError("Duty must be within [0.0, 1.0], got " + fmt_repr(duty));
    if (u_bus < 0.0) throw ProtocolError("Bus voltage cannot be negative, got " + fmt_repr(u_bus));
    return "SET:DUTY=" + fmt_f(duty, 4) + ",U_BUS=" + fmt_f(u_bus, 2) + "\n";
}

AsciiCommand decode_ascii_command(const std::string& raw_bytes) {
    const std::string text = ascii_text(raw_bytes);
    Scanner sc{text};
    // ^SET:DUTY=([0-9.]+)(?:,U_BUS=([0-9.]+))?$
    bool ok = sc.literal("SET:DUTY=");
    const std::string duty = ok ? sc.run("0123456789.") : "";
    ok = ok && !duty.empty();
    std::string u_bus;
    bool has_u_bus = false;
    if (ok && !sc.at_end()) {
        has_u_bus = sc.literal(",U_BUS=");
        u_bus = has_u_bus ? sc.run("0123456789.") : "";
        ok = has_u_bus && !u_bus.empty();
    }
    if (!ok || !sc.at_end()) throw ProtocolError("Malformed ASCII command frame: '" + text + "'");
    AsciiCommand c;
    c.duty = to_float(duty, text);
    c.u_bus = has_u_bus ? to_float(u_bus, text) : 24.0;
    return c;
}

std::string encode_ascii_telemetry(double u_bus, double i_dc, double rpm, double temp_c, int status) {
    return "TLM:U_BUS=" + fmt_f(u_bus, 2) + ",I_DC=" + fmt_f(i_dc, 3) + ",RPM=" + fmt_f(rpm, 1) +
           ",TEMP_C=" + fmt_f(temp_c, 1) + ",STATUS=" + std::to_string(status) + "\n";
}

Telemetry decode_ascii_telemetry(const std::string& raw_bytes) {
    const std::string text = ascii_text(raw_bytes);
    Scanner sc{text};
    // ^TLM:U_BUS=([0-9.]+),I_DC=([0-9.-]+),RPM=([0-9.]+),TEMP_C=([0-9.-]+),STATUS=([0-9]+)$
    std::string u, i, r, t, s;
    bool ok = sc.literal("TLM:U_BUS=");
    if (ok) { u = sc.run("0123456789."); ok = !u.empty() && sc.literal(",I_DC="); }
    if (ok) { i = sc.run("0123456789.-"); ok = !i.empty() && sc.literal(",RPM="); }
    if (ok) { r = sc.run("0123456789."); ok = !r.empty() && sc.literal(",TEMP_C="); }
    if (ok) { t = sc.run("0123456789.-"); ok = !t.empty() && sc.literal(",STATUS="); }
    if (ok) { s = sc.run("0123456789"); ok = !s.empty() && sc.at_end(); }
    if (!ok) throw ProtocolError("Malformed ASCII telemetry frame: '" + text + "'");
    Telemetry m;
    m.u_bus = to_float(u, text);
    m.i_dc = to_float(i, text);
    m.rpm = to_float(r, text);
    m.temp_c = to_float(t, text);
    long long status = 0;
    const auto res = std::from_chars(s.data(), s.data() + s.size(), status);
    // Python ints have no limit; an int here does. A status that large is not a real frame.
    if (res.ec != std::errc() || status > 2147483647LL) throw ProtocolError("STATUS out of range in frame: '" + text + "'");
    m.status = static_cast<int>(status);
    return m;
}

// ------------------------------------------------------------------- JSON codec
std::string json_dumps(const Json& value, int indent, bool sort_keys) {
    std::string out;
    dump(out, value, indent, sort_keys, 0);
    return out;
}

std::string encode_json_frame(const Json& payload) { return json_dumps(payload) + "\n"; }

Json decode_json_frame(const std::string& raw_bytes) {
    // Python decodes UTF-8 first and the BOM then survives as a character json.loads rejects
    if (raw_bytes.compare(0, 3, "\xEF\xBB\xBF") == 0) throw ProtocolError("Failed to decode JSON frame: unexpected UTF-8 BOM");
    try {
        return Json::parse(py_strip(raw_bytes));
    } catch (const std::exception& e) {
        throw ProtocolError(std::string("Failed to decode JSON frame: ") + e.what());
    }
}

}  // namespace aether

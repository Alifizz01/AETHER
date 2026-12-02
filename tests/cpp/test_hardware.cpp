// Golden test: the C++ hardware layer must reproduce what the Python hardware layer wrote to
// tests/golden/hardware.json (made by tests/golden/dump_hardware.py).
//
// Every number is compared with  |a - b| <= 1e-9 + 1e-6 * max(|a|, |b|).  Booleans, strings and
// bytes (stored as hex) must match exactly, and so must the NAME of an expected exception. Plain
// main(), no framework, exit code 1 on any failure.
//
// Python exception -> C++ exception:  ProtocolError -> ProtocolError, ConnectionError ->
// ConnectionError, ValueError -> std::invalid_argument, OverflowError -> std::overflow_error.
// Where Python raises a different class for a frame the pattern already accepted or rejected
// (ValueError from float(), UnicodeDecodeError, KeyError, TypeError) the C++ port throws
// ProtocolError, and this test accepts exactly that substitution and nothing else.
//
// SAFETY DEVIATIONS. Three C++ behaviours differ from the Python on purpose (a nan duty is refused,
// not turned into full throttle; client_command_frame checks duty and u_bus in both modes). The
// golden file still holds the Python behaviour, so exactly those inputs are special-cased in
// t_bench() and t_wire(), asserted to throw, and counted in "safety deviations exercised".
//
// NOISE. The Python VirtualBench draws from random.Random, the C++ one from std::mt19937_64 and
// std::normal_distribution: the sequences differ for the same seed. So the golden comparison runs
// with every sigma at 0 (Python with a generator that returns 0.0), must match to 1e-6, and the
// noisy C++ output is checked apart in t_noise(): mean and standard deviation of thousands of
// samples against the configured sigma.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/emulator.hpp"
#include "aether/interface.hpp"
#include "aether/powertrain.hpp"
#include "aether/propeller.hpp"
#include "aether/protocol.hpp"
#include "aether/pyformat.hpp"
#include "aether/shadow.hpp"
#include "aether/summary.hpp"
#include "aether/supply.hpp"
#include "aether/wire.hpp"

using json = nlohmann::json;
using namespace aether;

#ifndef AETHER_GOLDEN_JSON
#error "AETHER_GOLDEN_JSON must be defined by CMake"
#endif

namespace {

long g_compared = 0;
long g_failed = 0;
long g_safety = 0;               // golden inputs where the C++ deliberately differs from Python (see the safety comments)
long g_section_start = 0;
double g_max_rel = 0.0;          // largest |a - b| / max(|a|, |b|) seen where max(|a|, |b|) > 1e-9
std::string g_max_rel_path;
std::string g_section;

void fail(const std::string& path, const std::string& msg) {
    ++g_failed;
    if (g_failed <= 40) std::printf("FAIL %s: %s\n", path.c_str(), msg.c_str());
}

// one boolean check, counted as one compared value
void check(bool ok, const std::string& path, const std::string& msg) {
    ++g_compared;
    if (!ok) fail(path, msg);
}

// numbers arrive as JSON numbers, or as "inf" / "-inf" / "nan" strings
bool as_double(const json& j, double& v) {
    if (j.is_number()) { v = j.get<double>(); return true; }
    if (j.is_string()) {
        const std::string s = j.get<std::string>();
        if (s == "inf") { v = INFINITY; return true; }
        if (s == "-inf") { v = -INFINITY; return true; }
        if (s == "nan") { v = NAN; return true; }
    }
    return false;
}
double D(const json& j) {
    double v = 0.0;
    if (!as_double(j, v)) throw std::runtime_error("not a number in golden file: " + j.dump());
    return v;
}
double D(const json& j, const char* key) { return D(j.at(key)); }
double D(const json& j, const char* key, double dflt) { return j.contains(key) && !j.at(key).is_null() ? D(j.at(key)) : dflt; }

bool close(double a, double b) {
    if (std::isnan(a) || std::isnan(b)) return std::isnan(a) && std::isnan(b);
    if (std::isinf(a) || std::isinf(b)) return a == b;
    return std::fabs(a - b) <= 1e-9 + 1e-6 * std::fmax(std::fabs(a), std::fabs(b));
}

void track(double e, double a, const std::string& path) {
    const double m = std::fmax(std::fabs(e), std::fabs(a));
    if (std::isfinite(e) && std::isfinite(a) && m > 1e-9 && std::fabs(e - a) / m > g_max_rel) {
        g_max_rel = std::fabs(e - a) / m;
        g_max_rel_path = path;
    }
}

// recursive compare of the expected (golden) tree against what the C++ produced
void cmp(const json& exp, const json& act, const std::string& path) {
    if (exp.is_object()) {
        if (!act.is_object()) { ++g_compared; fail(path, "expected an object"); return; }
        for (auto it = exp.begin(); it != exp.end(); ++it) {
            if (!act.contains(it.key())) { ++g_compared; fail(path + "/" + it.key(), "missing in C++ result"); continue; }
            cmp(it.value(), act.at(it.key()), path + "/" + it.key());
        }
        for (auto it = act.begin(); it != act.end(); ++it)
            if (!exp.contains(it.key())) { ++g_compared; fail(path + "/" + it.key(), "extra key in C++ result"); }
        return;
    }
    if (exp.is_array()) {
        if (!act.is_array() || act.size() != exp.size()) { ++g_compared; fail(path, "array size differs"); return; }
        for (std::size_t i = 0; i < exp.size(); ++i) cmp(exp[i], act[i], path + "[" + std::to_string(i) + "]");
        return;
    }
    ++g_compared;
    if (exp.is_null()) { if (!act.is_null()) fail(path, "expected null"); return; }
    if (exp.is_boolean()) {
        if (!act.is_boolean() || act.get<bool>() != exp.get<bool>()) fail(path, "bool differs");
        return;
    }
    double e = 0.0, a = 0.0;
    if (as_double(exp, e)) {
        if (!as_double(act, a)) { fail(path, "expected a number"); return; }
        if (!close(e, a)) fail(path, "expected " + std::to_string(e) + " got " + std::to_string(a));
        track(e, a, path);
        return;
    }
    if (exp.is_string()) {
        if (!act.is_string() || act.get<std::string>() != exp.get<std::string>()) fail(path, "string differs: expected '" + exp.get<std::string>() + "'");
        return;
    }
    fail(path, "unhandled json type");
}

// bit-exact double compare (for rounding, where 1e-6 would hide a wrong last digit)
void cmp_exact(double e, double a, const std::string& path) {
    ++g_compared;
    const bool same = (std::isnan(e) && std::isnan(a)) || (e == a && std::signbit(e) == std::signbit(a));
    if (!same) fail(path, "expected " + fmt_repr(e) + " got " + fmt_repr(a));
}

void begin(const char* name) { g_section = name; g_section_start = g_compared; }
void end() { std::printf("  %-22s %8ld values\n", g_section.c_str(), g_compared - g_section_start); }

// ---------------------------------------------------------------- bytes as hex
std::string from_hex(const std::string& h) {
    std::string out;
    for (std::size_t i = 0; i + 1 < h.size(); i += 2) out += static_cast<char>(std::stoi(h.substr(i, 2), nullptr, 16));
    return out;
}
std::string to_hex(const std::string& s) {
    static const char* d = "0123456789abcdef";
    std::string out;
    for (unsigned char c : s) { out += d[c >> 4]; out += d[c & 15]; }
    return out;
}

// ---------------------------------------------------------------- exceptions
std::string exc_name(const std::exception_ptr& p, std::string* msg = nullptr) {
    try {
        std::rethrow_exception(p);
    } catch (const ProtocolError& e) { if (msg) *msg = e.what(); return "ProtocolError";
    } catch (const ConnectionError& e) { if (msg) *msg = e.what(); return "ConnectionError";
    } catch (const std::overflow_error& e) { if (msg) *msg = e.what(); return "OverflowError";
    } catch (const std::invalid_argument& e) { if (msg) *msg = e.what(); return "ValueError";
    } catch (const NotConverged& e) { if (msg) *msg = e.what(); return "NotConverged";
    } catch (const ThrustUnreachable& e) { if (msg) *msg = e.what(); return "ThrustUnreachable";
    } catch (const std::exception& e) { if (msg) *msg = e.what(); return std::string("other: ") + e.what();
    }
}

// run f, return "" or the C++ exception name
std::string run_name(const std::function<void()>& f, std::string* msg = nullptr) {
    try {
        f();
        return "";
    } catch (...) {
        return exc_name(std::current_exception(), msg);
    }
}

// Python names the C++ port maps onto ProtocolError, see the header comment
bool names_match(const std::string& golden, const std::string& actual, bool lenient) {
    if (golden == actual) return true;
    if (!lenient || actual != "ProtocolError") return false;
    return golden == "ValueError" || golden == "UnicodeDecodeError" || golden == "KeyError" || golden == "TypeError";
}

// golden record: {"ok": x} or {"raises": name, "message": text}. f returns the C++ result as json.
// lenient: ProtocolError may stand in for the Python classes above. Messages are compared for the
// ProtocolErrors whose text the port copies.
void check_record(const json& rec, const std::string& path, const std::function<json()>& f, bool lenient = false) {
    json out;
    std::string msg;
    const std::string name = run_name([&] { out = f(); }, &msg);
    if (rec.contains("raises")) {
        const std::string want = rec.at("raises").get<std::string>();
        check(names_match(want, name, lenient), path, "expected raise " + want + ", got '" + name + "'");
        if (want == "ProtocolError" && name == "ProtocolError" && rec.contains("message")) {
            std::string m = rec.at("message").get<std::string>();
            m = m.substr(0, m.find('\0'));          // what() is a C string: it ends at an embedded NUL byte
            const bool copied = m.rfind("Malformed", 0) == 0 || m.rfind("Duty must", 0) == 0 || m.rfind("Bus voltage", 0) == 0;
            if (copied) check(m == msg, path + "/message", "message '" + msg + "' differs from '" + m + "'");
        }
    } else {
        if (!name.empty()) { check(false, path, "unexpected exception " + name + ": " + msg); return; }
        cmp(rec.at("ok"), out, path);
    }
}

json telemetry_json(const Telemetry& t) {
    return {{"u_bus", t.u_bus}, {"i_dc", t.i_dc}, {"rpm", t.rpm}, {"temp_c", t.temp_c}, {"status", t.status}};
}

// ================================================================ pyformat
void t_pyformat(const json& g) {
    begin("pyformat");
    int k = 0;
    for (const auto& e : g.at("repr")) cmp(e.at("out"), json(fmt_repr(D(e.at("x")))), "repr[" + std::to_string(k++) + "]");
    k = 0;
    for (const auto& e : g.at("fixed"))
        cmp(e.at("out"), json(fmt_f(D(e.at("x")), e.at("prec").get<int>(), e.at("plus").get<bool>())), "fixed[" + std::to_string(k++) + "]");
    k = 0;
    for (const auto& e : g.at("general"))
        cmp(e.at("out"), json(fmt_g(D(e.at("x")), e.at("prec").get<int>(), e.at("plus").get<bool>())), "general[" + std::to_string(k++) + "]");
    k = 0;
    for (const auto& e : g.at("round"))
        cmp_exact(D(e.at("out")), round_digits(D(e.at("x")), e.at("nd").get<int>()), "round[" + std::to_string(k++) + "]");
    k = 0;
    for (const auto& e : g.at("pad"))
        cmp(e.at("out"), json(pad_left(e.at("s").get<std::string>(), e.at("width").get<std::size_t>())), "pad[" + std::to_string(k++) + "]");
    end();
}

// ================================================================ protocol
void t_protocol(const json& g) {
    begin("protocol");
    int k = 0;
    for (const auto& c : g.at("encode_ascii_command")) {
        const std::string path = "encode_ascii_command[" + std::to_string(k++) + "]";
        check_record(c, path, [&]() -> json {                // "ok" is the hex of the bytes
            const double duty = D(c, "duty");
            const std::string bytes = c.at("u_bus").is_null() ? encode_ascii_command(duty) : encode_ascii_command(duty, D(c, "u_bus"));
            return to_hex(bytes);
        });
    }
    k = 0;
    for (const auto& c : g.at("decode_ascii_command")) {
        const std::string path = "decode_ascii_command[" + std::to_string(k++) + "]";
        check_record(c, path, [&]() -> json {
            const AsciiCommand a = decode_ascii_command(from_hex(c.at("hex").get<std::string>()));
            return {{"duty", a.duty}, {"u_bus", a.u_bus}};
        }, true);
    }
    k = 0;
    for (const auto& c : g.at("encode_ascii_telemetry")) {
        const std::string path = "encode_ascii_telemetry[" + std::to_string(k++) + "]";
        check_record(c, path, [&]() -> json {
            const double u = D(c, "u_bus"), i = D(c, "i_dc"), r = D(c, "rpm"), t = D(c, "temp_c");
            return to_hex(c.at("status").is_null() ? encode_ascii_telemetry(u, i, r, t)
                                                   : encode_ascii_telemetry(u, i, r, t, c.at("status").get<int>()));
        });
    }
    k = 0;
    for (const auto& c : g.at("decode_ascii_telemetry")) {
        const std::string path = "decode_ascii_telemetry[" + std::to_string(k++) + "]";
        check_record(c, path, [&]() -> json { return telemetry_json(decode_ascii_telemetry(from_hex(c.at("hex").get<std::string>()))); }, true);
    }
    k = 0;
    for (const auto& c : g.at("decode_ascii_telemetry_python_only")) {      // Python accepts, the port refuses
        const std::string path = "decode_ascii_telemetry_python_only[" + std::to_string(k++) + "]";
        const std::string name = run_name([&] { decode_ascii_telemetry(from_hex(c.at("hex").get<std::string>())); });
        check(name == "ProtocolError", path, "expected ProtocolError, got '" + name + "'");
    }
    k = 0;
    for (const auto& c : g.at("encode_json_frame")) {
        const std::string path = "encode_json_frame[" + std::to_string(k++) + "]";
        Json payload = Json::parse(c.at("payload_text").get<std::string>());
        for (auto it = c.at("fix").begin(); it != c.at("fix").end(); ++it) payload[it.key()] = D(it.value());
        cmp(c.at("hex"), json(to_hex(encode_json_frame(payload))), path);
    }
    k = 0;
    for (const auto& c : g.at("decode_json_frame")) {
        const std::string path = "decode_json_frame[" + std::to_string(k++) + "]";
        check_record(c, path, [&]() -> json {
            const Json j = decode_json_frame(from_hex(c.at("hex").get<std::string>()));
            return json::parse(j.dump());
        });
    }
    k = 0;
    for (const auto& c : g.at("decode_json_python_only")) {                  // NaN / Infinity tokens: not ported
        const std::string path = "decode_json_python_only[" + std::to_string(k++) + "]";
        const std::string name = run_name([&] { decode_json_frame(from_hex(c.at("hex").get<std::string>())); });
        check(name == "ProtocolError" || name.empty(), path, "unexpected exception '" + name + "'");
    }
    // behaviour that no Python run can show: json_dumps options
    {
        Json j = Json::object();
        j["b"] = 1;
        j["a"] = Json::array({1, 2});
        j["c"] = Json::object();
        check(json_dumps(j) == "{\"b\": 1, \"a\": [1, 2], \"c\": {}}", "json_dumps/compact", json_dumps(j));
        check(json_dumps(j, -1, true) == "{\"a\": [1, 2], \"b\": 1, \"c\": {}}", "json_dumps/sort_keys", json_dumps(j, -1, true));
        check(json_dumps(j, 2) == "{\n  \"b\": 1,\n  \"a\": [\n    1,\n    2\n  ],\n  \"c\": {}\n}", "json_dumps/indent", json_dumps(j, 2));
    }
    end();
}

// ================================================================ VirtualBench, noise off
VirtualBenchParams bench_params(const json& p) {
    VirtualBenchParams v;
    v.noise_i_dc_std = v.noise_rpm_std = v.noise_v_std = v.noise_temp_std = 0.0;      // noise off
    if (p.contains("k_e")) v.k_e = D(p, "k_e");
    if (p.contains("r_phase_20c")) v.r_phase_20c = D(p, "r_phase_20c");
    if (p.contains("r_internal_pack")) v.r_internal_pack = D(p, "r_internal_pack");
    if (p.contains("c_q")) v.c_q = D(p, "c_q");
    if (p.contains("adc_bits")) v.adc_bits = p.at("adc_bits").get<int>();
    if (p.contains("v_full_scale")) v.v_full_scale = D(p, "v_full_scale");
    if (p.contains("i_full_scale")) v.i_full_scale = D(p, "i_full_scale");
    if (p.contains("temp_ambient")) v.temp_ambient = D(p, "temp_ambient");
    return v;
}

json bench_state(const VirtualBench& b) {
    return {{"duty", b.duty()}, {"u_bus_source", b.u_bus_source()}, {"motor_temp", b.motor_temp},
            {"connected", b.connected()}, {"fault", b.fault_mode()}};
}

void t_bench(const json& g) {
    begin("bench (noise off)");
    int k = 0;
    for (const auto& c : g) {
        const std::string name = c.at("name").get<std::string>();
        VirtualBench b(bench_params(c.at("params")));
        std::size_t n = 0;
        for (const auto& op : c.at("ops")) {
            const std::string path = "bench[" + std::to_string(k) + " " + name + "][" + std::to_string(n) + "]";
            const json& want = c.at("results")[n++];
            const std::string kind = op.at("op").get<std::string>();
            json out = json(nullptr);
            // SAFETY DEVIATION: Python turned a nan duty into 1.0. The C++ must refuse it (and keep its
            // state); then the Python outcome is applied by hand so the rest of the scenario still
            // compares with the golden. The golden state after the op is the Python one.
            if (kind == "command" && std::isnan(D(op, "duty")) && b.connected()) {
                const json before = bench_state(b);
                const double u = op.contains("u_bus") ? D(op, "u_bus") : 24.0;
                std::string m;
                const std::string e = run_name([&] { b.command_duty(D(op, "duty"), u); }, &m);
                check(e == "ValueError" && m == "duty is not a number", path + "/safety nan duty", "expected invalid_argument 'duty is not a number', got '" + e + "': " + m);
                cmp(before, bench_state(b), path + "/safety nan duty leaves the state");
                ++g_safety;
                b.command_duty(1.0, u);          // what Python did
            }
            const std::string exc = run_name([&] {
                if (kind == "connect") b.connect();
                else if (kind == "disconnect") b.disconnect();
                else if (kind == "command") {
                    if (std::isnan(D(op, "duty")) && b.connected()) return;      // handled above
                    if (op.contains("u_bus")) b.command_duty(D(op, "duty"), D(op, "u_bus")); else b.command_duty(D(op, "duty"));
                }
                else if (kind == "fault") b.inject_fault(op.at("type").get<std::string>());
                else if (kind == "read") out = telemetry_json(b.read_telemetry());
            });
            if (want.contains("raises")) check(exc == want.at("raises").get<std::string>(), path, "expected raise " + want.at("raises").get<std::string>() + ", got '" + exc + "'");
            else { check(exc.empty(), path, "unexpected exception " + exc); cmp(want.at("ok"), out, path + "/ok"); }
            cmp(want.at("state"), bench_state(b), path + "/state");
        }
        ++k;
    }
    // command_and_read is command_duty followed by read_telemetry
    {
        VirtualBench a(bench_params(json::object())), b(bench_params(json::object()));
        a.connect();
        b.connect();
        const Telemetry t1 = a.command_and_read(0.6, 24.0);
        b.command_duty(0.6, 24.0);
        const Telemetry t2 = b.read_telemetry();
        check(t1.u_bus == t2.u_bus && t1.i_dc == t2.i_dc && t1.rpm == t2.rpm && t1.temp_c == t2.temp_c && t1.status == t2.status,
              "bench/command_and_read", "differs from command_duty + read_telemetry");
        BenchInterface& iface = a;      // the abstract interface is all the app sees
        check(iface.command_and_read(0.3).rpm > 0.0, "bench/interface", "no speed at duty 0.3");
    }
    end();
}

// ================================================================ VirtualBench, noise on
// Mean and standard deviation of a few thousand noisy samples against the configured sigma. The
// reference is the same bench with noise off and a 40-bit ADC (the true value before digitising).
// The spread to expect is sqrt(sigma^2 + step^2 / 12): digitising adds its own rounding noise.
void t_noise() {
    begin("bench noise (statistics)");
    const int n = 5000, warmup = 20;
    for (std::uint64_t seed : {42ULL, 2024ULL}) {
        VirtualBenchParams p;
        p.seed = seed;
        VirtualBenchParams q = p;
        q.noise_i_dc_std = q.noise_rpm_std = q.noise_v_std = q.noise_temp_std = 0.0;
        q.adc_bits = 40;
        VirtualBench noisy(p), ref(q);
        noisy.connect();
        ref.connect();
        noisy.command_duty(0.5, 24.0);
        ref.command_duty(0.5, 24.0);
        for (int i = 0; i < warmup; ++i) { noisy.read_telemetry(); ref.read_telemetry(); }     // the temperature settles
        const Telemetry truth = ref.read_telemetry();
        const char* names[4] = {"u_bus", "i_dc", "rpm", "temp_c"};
        // temp_c is rounded to 0.1 in the output, so its reference is the motor temperature itself
        const double want_mean[4] = {truth.u_bus, truth.i_dc, truth.rpm, ref.motor_temp};
        const double step[4] = {noisy.adc_v_lsb, noisy.adc_i_lsb, 0.1, 0.1};            // rpm and temp_c are rounded to 0.1
        const double sigma[4] = {p.noise_v_std, p.noise_i_dc_std, p.noise_rpm_std, p.noise_temp_std};
        double sum[4] = {0, 0, 0, 0}, sum2[4] = {0, 0, 0, 0};
        for (int i = 0; i < n; ++i) {
            const Telemetry t = noisy.read_telemetry();
            const double v[4] = {t.u_bus, t.i_dc, t.rpm, t.temp_c};
            for (int s = 0; s < 4; ++s) { sum[s] += v[s]; sum2[s] += v[s] * v[s]; }
        }
        for (int s = 0; s < 4; ++s) {
            const double mean = sum[s] / n;
            const double sd = std::sqrt((sum2[s] - n * mean * mean) / (n - 1));
            const double expect_sd = std::sqrt(sigma[s] * sigma[s] + step[s] * step[s] / 12.0);
            const std::string path = std::string("noise seed ") + std::to_string(seed) + " " + names[s];
            // the mean of n samples scatters by sigma / sqrt(n): allow 5 of those
            const double mean_tol = 5.0 * expect_sd / std::sqrt(static_cast<double>(n));
            check(std::fabs(mean - want_mean[s]) <= mean_tol, path + "/mean",
                  "mean " + fmt_g(mean, 8) + " vs " + fmt_g(want_mean[s], 8) + " tol " + fmt_g(mean_tol, 3));
            // the sample standard deviation of n samples scatters by about 1 / sqrt(2 n) = 1 %: allow 6 %
            check(std::fabs(sd / expect_sd - 1.0) <= 0.06, path + "/std",
                  "std " + fmt_g(sd, 6) + " vs " + fmt_g(expect_sd, 6));
        }
    }
    // the same seed gives the same noise, another seed does not, and no seed is allowed
    {
        VirtualBenchParams a, b, c;
        b.seed = 42;
        c.seed = 43;
        VirtualBench ba(a), bb(b), bc(c);
        for (VirtualBench* x : {&ba, &bb, &bc}) { x->connect(); x->command_duty(0.5, 24.0); }
        bool same_ab = true, same_ac = true;
        for (int i = 0; i < 20; ++i) {
            const Telemetry ta = ba.read_telemetry(), tb = bb.read_telemetry(), tc = bc.read_telemetry();
            same_ab = same_ab && ta.i_dc == tb.i_dc && ta.rpm == tb.rpm && ta.u_bus == tb.u_bus && ta.temp_c == tb.temp_c;
            same_ac = same_ac && ta.i_dc == tc.i_dc && ta.rpm == tc.rpm && ta.u_bus == tc.u_bus && ta.temp_c == tc.temp_c;
        }
        check(same_ab, "noise/same seed", "seed 42 twice gave different noise");
        check(!same_ac, "noise/other seed", "seeds 42 and 43 gave identical noise");
        VirtualBenchParams r1, r2;
        r1.seed = r2.seed = std::nullopt;
        VirtualBench x(r1), y(r2);
        x.connect(); y.connect();
        x.command_duty(0.5, 24.0); y.command_duty(0.5, 24.0);
        bool differ = false;
        for (int i = 0; i < 20; ++i) differ = differ || x.read_telemetry().i_dc != y.read_telemetry().i_dc;
        check(differ, "noise/no seed", "two unseeded benches gave the same noise");
    }
    end();
}

// ================================================================ wire
void t_wire(const json& g) {
    begin("wire");
    int k = 0;
    for (const auto& sc : g.at("exchanges")) {
        const WireMode mode = wire_mode_from_string(sc.at("mode").get<std::string>());
        VirtualBench bench(bench_params(sc.at("params")));
        bench.connect();                          // SocketBenchServer.start() connects the bench
        int n = 0;
        for (const auto& ex : sc.at("exchanges")) {
            const std::string path = "wire[" + std::to_string(k) + "][" + std::to_string(n++) + "]";
            const std::string request = from_hex(ex.at("request_hex").get<std::string>());
            if (ex.at("closed").get<bool>()) {
                // Python's server thread died on this frame and the connection was closed
                std::string name;
                try { serve_request(bench, request, mode); } catch (...) { name = exc_name(std::current_exception()); }
                check(names_match(ex.at("raises").get<std::string>(), name, true), path, "expected the failure of '" + ex.at("raises").get<std::string>() + "', got '" + name + "'");
            } else {
                std::string response;
                const std::string name = run_name([&] { response = serve_request(bench, request, mode); });
                check(name.empty(), path, "unexpected exception " + name);
                cmp(ex.at("response_hex"), json(to_hex(response)), path + "/response");
            }
        }
        ++k;
    }
    // the same line with its "\n" on, and a disconnected bench
    {
        VirtualBench b(bench_params(json::object())), b2(bench_params(json::object()));
        b.connect(); b2.connect();
        const std::string r1 = serve_request(b, "SET:DUTY=0.5,U_BUS=24", WireMode::Ascii);
        const std::string r2 = serve_request(b2, "SET:DUTY=0.5,U_BUS=24\n", WireMode::Ascii);
        check(r1 == r2 && !r1.empty() && r1.back() == '\n', "wire/newline", "line with and without \\n differ");
        VirtualBench off(bench_params(json::object()));
        check(run_name([&] { serve_request(off, "SET:DUTY=0.5", WireMode::Ascii); }) == "ConnectionError", "wire/disconnected", "no ConnectionError");
        check(wire_mode_from_string("ascii") == WireMode::Ascii && wire_mode_from_string("ASCII") == WireMode::Ascii &&
              wire_mode_from_string("json") == WireMode::Json && wire_mode_from_string("JSON") == WireMode::Json &&
              wire_mode_from_string("tcp") == WireMode::Json, "wire/mode", "mode text");
    }
    k = 0;
    for (const auto& stream : g.at("extract_lines")) {
        std::string buffer;
        int n = 0;
        for (const auto& st : stream) {
            const std::string path = "extract_lines[" + std::to_string(k) + "][" + std::to_string(n++) + "]";
            buffer += from_hex(st.at("chunk_hex").get<std::string>());
            json lines = json::array();
            for (const auto& l : extract_lines(buffer)) lines.push_back(to_hex(l));
            cmp(st.at("lines_hex"), lines, path + "/lines");
            cmp(st.at("rest_hex"), json(to_hex(buffer)), path + "/rest");
        }
        ++k;
    }
    k = 0;
    for (const auto& c : g.at("client_command")) {
        const std::string path = "client_command[" + std::to_string(k++) + "]";
        const WireMode mode = wire_mode_from_string(c.at("mode").get<std::string>());
        const double duty = D(c, "duty"), u_bus = D(c, "u_bus");
        // SAFETY DEVIATION: Python built a frame (JSON mode: for any duty and u_bus, ASCII mode: for a
        // nan or infinite u_bus). The C++ must throw ProtocolError for a duty that is not finite and
        // within 0..1 and for a u_bus that is not finite and not negative.
        const bool invalid = !(std::isfinite(duty) && duty >= 0.0 && duty <= 1.0) || !(std::isfinite(u_bus) && u_bus >= 0.0);
        if (invalid && c.contains("ok")) {
            check(run_name([&] { client_command_frame(mode, duty, u_bus); }) == "ProtocolError", path + "/safety invalid command", "no ProtocolError for an invalid duty or u_bus");
            ++g_safety;
        } else {
            check_record(c, path, [&]() -> json { return to_hex(client_command_frame(mode, duty, u_bus)); });
        }
    }
    k = 0;
    for (const auto& c : g.at("client_read")) {
        const std::string path = "client_read[" + std::to_string(k++) + "]";
        const WireMode mode = wire_mode_from_string(c.at("mode").get<std::string>());
        // what the app's transport does: append what arrives, take the first complete line
        check_record(c, path, [&]() -> json {
            std::string buffer;
            for (const auto& h : c.at("chunks_hex")) {
                buffer += from_hex(h.get<std::string>());
                const std::vector<std::string> lines = extract_lines(buffer);
                if (!lines.empty()) return telemetry_json(parse_telemetry_frame(mode, lines.front() + "\n"));
            }
            throw ConnectionError("closed");
        });
    }
    // a JSON telemetry frame without "status" reads as status 0 (Python returns a dict without the key)
    {
        const Telemetry t = parse_telemetry_frame(WireMode::Json, "{\"u_bus\": 1, \"i_dc\": 2, \"rpm\": 3, \"temp_c\": 4}\n");
        check(t.status == 0 && t.u_bus == 1.0 && t.temp_c == 4.0, "wire/json no status", "defaults");
        check(run_name([&] { parse_telemetry_frame(WireMode::Json, "{\"u_bus\": 1}\n"); }) == "ProtocolError", "wire/json missing field", "no ProtocolError");
    }
    end();
}

// ================================================================ shadow and summary
// a powertrain from a golden config. Everything is owned here so the pointers inside Powertrain stay valid.
struct Rig {
    Cell_simple cell;
    Pack pack;
    Inverter inv;
    Motor mot;
    Propeller prop;
    std::unique_ptr<Supply> supply;
    Powertrain pt;

    explicit Rig(const json& c)
        : cell(c.at("cell").at("chemistry").get<std::string>(), D(c.at("cell"), "capacity_ah"), D(c.at("cell"), "r_internal"),
               D(c.at("cell"), "u_full"), D(c.at("cell"), "u_empty"), D(c.at("cell"), "i_max"), D(c.at("cell"), "r_thermal", 0.1),
               D(c.at("cell"), "soc", 1.0), D(c.at("cell"), "mass_kg", 0.050)),
          pack(cell, c.at("pack").at("n_series").get<int>(), c.at("pack").at("n_parallel").get<int>(), D(c.at("pack"), "r_wiring")),
          inv(c.at("inverter").at("name").get<std::string>(), D(c.at("inverter"), "i_max"), D(c.at("inverter"), "u_max"),
              D(c.at("inverter"), "r_ds_on", 0.010)),
          mot(c.at("motor").at("name").get<std::string>(), D(c.at("motor"), "k_e"), D(c.at("motor"), "R_phase"),
              D(c.at("motor"), "i_no_load"), c.at("motor").at("pole_pairs").get<int>(), D(c.at("motor"), "i_max"),
              D(c.at("motor"), "v_max")),
          prop(c.at("propeller").at("name").get<std::string>(), D(c.at("propeller"), "diameter_in"), D(c.at("propeller"), "pitch_in"),
               D(c.at("propeller"), "c_t"), D(c.at("propeller"), "c_q")),
          pt(pack, inv, mot, &prop) {
        if (!c.at("supply").is_null()) {
            supply = std::make_unique<Supply>(D(c.at("supply"), "u_set"), D(c.at("supply"), "r_source"));
            pt.pack = supply.get();
        }
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
};

json row_json(const ShadowRow& r) {
    return {{"t", r.t}, {"throttle", r.throttle}, {"real_u_bus", r.real_u_bus}, {"sim_u_bus", r.sim_u_bus},
            {"real_i_dc", r.real_i_dc}, {"sim_i_dc", r.sim_i_dc}, {"real_rpm", r.real_rpm}, {"sim_rpm", r.sim_rpm}};
}
ShadowRow row_from(const json& j) {
    ShadowRow r;
    r.t = D(j, "t"); r.throttle = D(j, "throttle");
    r.real_u_bus = D(j, "real_u_bus"); r.sim_u_bus = D(j, "sim_u_bus");
    r.real_i_dc = D(j, "real_i_dc"); r.sim_i_dc = D(j, "sim_i_dc");
    r.real_rpm = D(j, "real_rpm"); r.sim_rpm = D(j, "sim_rpm");
    return r;
}
Profile profile_from(const json& p) {
    Profile out;
    for (const auto& seg : p) out.push_back({D(seg[0]), D(seg[1])});
    return out;
}
json summary_json(const Summary& s) {
    json by = json::object();
    for (const auto& b : s.by_signal)
        by[b.signal] = {{"n", b.n}, {"mean_error", b.mean_error}, {"spread", b.spread}, {"worst_error", b.worst_error},
                        {"worst_point", b.worst_point}, {"systematic", b.systematic}, {"n_fail", b.n_fail}};
    return {{"n_rows", s.n_rows}, {"n_pass", s.n_pass}, {"n_fail", s.n_fail}, {"n_missing", s.n_missing},
            {"by_signal", by}, {"verdict", s.verdict}};
}
std::vector<ValidationRow> vrows_from(const json& rows) {
    std::vector<ValidationRow> out;
    for (const auto& r : rows) {
        ValidationRow v;
        v.point = r.at("point").get<std::string>();
        v.signal = r.at("signal").get<std::string>();
        if (!r.at("error").is_null()) v.error = D(r.at("error"));
        v.verdict = r.at("verdict").get<std::string>();
        out.push_back(v);
    }
    return out;
}

void t_shadow(const json& g) {
    begin("shadow");
    int k = 0;
    for (const auto& c : g.at("throttle_at"))
        cmp_exact(D(c.at("out")), throttle_at(profile_from(c.at("profile")), D(c.at("t"))), "throttle_at[" + std::to_string(k++) + "]");
    k = 0;
    for (const auto& c : g.at("predict")) {
        const std::string path = "predict[" + std::to_string(k++) + "]";
        Rig rig(c.at("cfg"));
        check_record(c, path, [&]() -> json {
            const ShadowPrediction p = c.at("rho").is_null() ? predict(rig.pt, D(c, "duty")) : predict(rig.pt, D(c, "duty"), D(c, "rho"));
            return {{"u_bus", p.u_bus}, {"i_dc", p.i_dc}, {"rpm", p.rpm}};
        });
    }
    k = 0;
    for (const auto& r : g.at("runs")) {
        const std::string name = r.at("name").get<std::string>();
        const std::string path = "run[" + std::to_string(k++) + " " + name + "]";
        Rig rig(r.at("cfg"));
        VirtualBench bench(bench_params(r.at("bench_params")));
        bench.connect();
        if (!r.at("fault").is_null()) bench.inject_fault(r.at("fault").get<std::string>());
        ShadowOptions o;
        const json& opts = r.at("opts");
        o.dt = D(opts, "dt", o.dt);
        o.u_bus = D(opts, "u_bus", o.u_bus);
        o.i_limit = D(opts, "i_limit", o.i_limit);
        o.max_step = D(opts, "max_step", o.max_step);
        o.duty_gain = D(opts, "duty_gain", o.duty_gain);
        o.drain = opts.contains("drain") && opts.at("drain").get<bool>();
        std::vector<double> waits;
        if (r.at("with_sleep").get<bool>()) o.wait = [&waits](double dt) { waits.push_back(dt); };
        ShadowRun result;
        const std::string name_exc = run_name([&] { result = shadow_run(bench, rig.pt, profile_from(r.at("profile")), o); });
        if (r.contains("raises")) {
            check(name_exc == r.at("raises").get<std::string>(), path, "expected raise " + r.at("raises").get<std::string>() + ", got '" + name_exc + "'");
        } else {
            check(name_exc.empty(), path, "unexpected exception " + name_exc);
            json rows = json::array();
            for (const auto& row : result.rows) rows.push_back(row_json(row));
            cmp(r.at("ok").at("rows"), rows, path + "/rows");
            cmp(r.at("ok").at("reason"), json(result.reason), path + "/reason");
        }
        cmp(r.at("bench_duty_after"), json(bench.duty()), path + "/bench_duty_after");      // every exit path parks the motor
        cmp(r.at("model_soc_after"), json(rig.pt.pack->soc()), path + "/model_soc_after");
        cmp(r.at("sleep_calls"), json(waits), path + "/wait_calls");
    }
    k = 0;
    for (const auto& c : g.at("grade")) {
        const std::string path = "grade[" + std::to_string(k++) + " " + c.at("run").get<std::string>() + "]";
        std::vector<ShadowRow> rows;
        for (const auto& r : c.at("rows")) rows.push_back(row_from(r));
        std::map<std::string, double> tol;
        if (!c.at("tolerances").is_null())
            for (auto it = c.at("tolerances").begin(); it != c.at("tolerances").end(); ++it) tol[it.key()] = D(it.value());
        cmp(c.at("out"), summary_json(grade(rows, tol)), path);
    }
    end();
}

// should_stop: stop after N ticks gives N rows, the bench is left at duty 0, the run says it was stopped.
// A should_stop that never fires, or none at all, changes nothing (the golden runs above cover the empty one).
void t_shadow_stop(const json& runs) {
    begin("shadow_stop");
    const json* base = nullptr;
    for (const auto& r : runs)
        if (r.at("fault").is_null() && !r.contains("raises") && r.at("ok").at("reason") == "done") { base = &r; break; }
    check(base != nullptr, "shadow_stop/base", "no golden run without fault to reuse");
    if (!base) { end(); return; }
    const json& r = *base;
    auto go = [&](const std::function<bool()>& stop, ShadowRun& out, double& duty_after) {
        Rig rig(r.at("cfg"));
        VirtualBench bench(bench_params(r.at("bench_params")));
        bench.connect();
        ShadowOptions o;
        o.dt = D(r.at("opts"), "dt", o.dt);
        o.u_bus = D(r.at("opts"), "u_bus", o.u_bus);
        o.max_step = D(r.at("opts"), "max_step", o.max_step);
        o.should_stop = stop;
        out = shadow_run(bench, rig.pt, profile_from(r.at("profile")), o);
        duty_after = bench.duty();
    };
    ShadowRun plain, never, cut;
    double d_plain = -1, d_never = -1, d_cut = -1;
    go({}, plain, d_plain);
    go([] { return false; }, never, d_never);
    int asked = 0;
    const int N = 3;
    go([&] { return asked++ >= N; }, cut, d_cut);
    check(plain.rows.size() > static_cast<size_t>(N), "shadow_stop/length", "the golden run is too short for the stop test");
    check(!plain.stopped && plain.reason == "done" && !never.stopped && never.reason == "done", "shadow_stop/not stopped", "stopped flag or reason without a stop");
    bool same = plain.rows.size() == never.rows.size();
    for (size_t i = 0; same && i < plain.rows.size(); ++i) same = row_json(plain.rows[i]) == row_json(never.rows[i]);
    check(same, "shadow_stop/unchanged", "a should_stop that never fires changed the rows");
    check(cut.rows.size() == static_cast<size_t>(N) && cut.stopped, "shadow_stop/rows", "stop after 3 ticks gave " + std::to_string(cut.rows.size()) + " rows");
    check(cut.reason == "stopped by the user at t=" + fmt_f(N * D(r.at("opts"), "dt", 0.5), 1) + " s", "shadow_stop/reason", "reason '" + cut.reason + "'");
    bool prefix = true;
    for (size_t i = 0; i < cut.rows.size() && i < plain.rows.size(); ++i) prefix = prefix && row_json(cut.rows[i]) == row_json(plain.rows[i]);
    check(prefix, "shadow_stop/prefix", "the rows before the stop differ from the full run");
    check(d_cut == 0.0 && d_plain == 0.0 && d_never == 0.0, "shadow_stop/duty 0", "last commanded duty " + std::to_string(d_cut));
    end();
}

void t_summary(const json& g) {
    begin("summary");
    int k = 0;
    for (const auto& c : g) {
        const std::string path = "summary[" + std::to_string(k++) + " " + c.at("name").get<std::string>() + "]";
        const Summary s = summary(vrows_from(c.at("rows")), D(c, "bias_ratio"));
        cmp(c.at("out"), summary_json(s), path);
        if (!s.by_signal.empty()) check(s.find(s.by_signal.front().signal) == &s.by_signal.front(), path + "/find", "find()");
        check(s.find("no such signal") == nullptr, path + "/find missing", "find() of a missing signal");
    }
    end();
}

}  // namespace

int main(int argc, char** argv) {
    const std::string golden_path = argc > 1 ? argv[1] : AETHER_GOLDEN_JSON;
    std::ifstream in(golden_path, std::ios::binary);
    if (!in) {
        std::printf("cannot open %s\n", golden_path.c_str());
        return 1;
    }
    json g;
    try {
        g = json::parse(in);
    } catch (const std::exception& e) {
        std::printf("cannot parse %s: %s\n", golden_path.c_str(), e.what());
        return 1;
    }
    std::printf("golden file %s\n", golden_path.c_str());

    try {
        t_pyformat(g.at("pyformat"));
        t_protocol(g.at("protocol"));
        t_bench(g.at("bench"));
        t_noise();
        t_wire(g.at("wire"));
        t_shadow(g.at("shadow"));
        t_summary(g.at("shadow").at("summary"));
        t_shadow_stop(g.at("shadow").at("runs"));
    } catch (const std::exception& e) {
        std::printf("test aborted by exception: %s\n", e.what());
        return 1;
    }

    std::printf("safety deviations exercised: %ld\n", g_safety);
    std::printf("compared %ld values, %ld failed\n", g_compared, g_failed);
    std::printf("largest relative difference %.3g at %s\n", g_max_rel, g_max_rel_path.c_str());
    std::printf(g_failed == 0 ? "PASS hardware_golden\n" : "FAIL hardware_golden\n");
    return g_failed == 0 ? 0 : 1;
}

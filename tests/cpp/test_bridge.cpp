// Test of the bench bridge core (firmware/bench_bridge/core, plain C99) on the PC. Plain main(), no
// framework, pass / fail counter, exit code 1 on any failure.
//
//   1. protocol cross-check against aether::decode_ascii_command / encode_ascii_* in both directions
//   2. framer robustness: garbage, over-long lines, chunking, two commands in one chunk, CR LF
//   3. supervisor scenarios with time stepping, one per rule
//   4. randomized sequences of commands and faults with invariants checked after every step
//   5. conversions against hand-computed values
//
// What this does NOT prove: anything about the STM32 hal (registers, timing, pins). That code has never
// run on a chip. This test runs the core only.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "aether/protocol.hpp"
#include "bridge_core.h"

namespace {

long g_checks = 0;
long g_failed = 0;
long g_random_steps = 0;

#define CHECK(cond)                                                                        \
    do {                                                                                   \
        ++g_checks;                                                                        \
        if (!(cond)) {                                                                     \
            ++g_failed;                                                                    \
            if (g_failed <= 40) std::printf("FAIL line %d: %s\n", __LINE__, #cond);        \
        }                                                                                  \
    } while (0)

std::string printable(const std::string& s) {
    std::string o;
    for (unsigned char c : s) {
        char b[8];
        if (c >= 32 && c < 127) { o += static_cast<char>(c); }
        else { std::snprintf(b, sizeof b, "\\x%02x", c); o += b; }
    }
    return o;
}

bool close_rel(double a, double b, double rel) {
    if (a == b) return true;
    return std::fabs(a - b) <= rel * std::fmax(std::fabs(a), std::fabs(b));
}

// ------------------------------------------------------------------------------ 1. protocol
struct Ref { bool ok; double duty, u; };

Ref ref_decode(const std::string& s) {
    try {
        const aether::AsciiCommand c = aether::decode_ascii_command(s);
        return {true, c.duty, c.u_bus};
    } catch (const std::exception&) {
        return {false, 0.0, 0.0};
    }
}

long g_both_accept = 0, g_both_reject = 0;

// the C decoder and the C++ decoder must agree on accept / reject and on the values
void cross_one(const std::string& line, bool exact) {
    br_command c{};
    const int rc = br_decode_command(line.data(), line.size(), &c);
    const Ref r = ref_decode(line);
    const bool ok = rc == BR_OK;
    if (ok != r.ok) {
        ++g_checks;
        ++g_failed;
        if (g_failed <= 40) std::printf("FAIL decode disagrees on '%s': C ok=%d, C++ ok=%d\n", printable(line).c_str(), ok, r.ok);
        return;
    }
    if (!ok) { ++g_both_reject; CHECK(true); return; }
    ++g_both_accept;
    const bool same = exact ? (c.duty == r.duty && c.u_bus == r.u) : (close_rel(c.duty, r.duty, 1e-13) && close_rel(c.u_bus, r.u, 1e-13));
    if (!same) {
        ++g_checks;
        ++g_failed;
        if (g_failed <= 40) std::printf("FAIL decode values on '%s': C %.17g %.17g, C++ %.17g %.17g\n", printable(line).c_str(), c.duty, c.u_bus, r.duty, r.u);
    } else {
        CHECK(true);
    }
}

void test_protocol_decode() {
    const char* prefixes[] = {"SET:DUTY=", "SET:DUTY= ", "set:duty=", "SET:DUTY", "SET: DUTY=", "SET:DUTY==", "SET:DUTY=+"};
    const char* duties[] = {"0", "0.0", "0.0000", "1", "1.0", "1.0000", "0.5", "0.5000", "0.1234", "0.00001", "0.123456789012", "00.5",
                            ".5", "5.", "1.5", "2", "10", "99999", "1.2.3", "..", ".", " ", "", "-1", "1e3", "0x1", "0,5", "NaN", "nan",
                            "inf", "1_0", "0.5 ", "000000000000000000000000000000.5", "0.9999999999999999999"};
    const char* tails[] = {"", ",U_BUS=24.00", ",U_BUS=0", ",U_BUS=0.0", ",U_BUS=12", ",U_BUS=", ",U_BUS=1.2.3", ",U_BUS=-1", ",U_BUS=.",
                           ",U_BUS=60.5", ",U_BUS=24,", ",X=1", ",U_BUS=24.00,", ",U_BUS=24 ", ", U_BUS=24", ",U_BUS=24.00,U_BUS=1", ",u_bus=3"};
    const char* wraps[] = {"", " ", "\r", "\r\n", "\t", "\x1c", "\x0b", "\x1f \x1f", "\xc3\xa4", "\xff"};
    long n = 0;
    for (const char* w : wraps)
        for (const char* p : prefixes)
            for (const char* d : duties)
                for (const char* t : tails) {
                    cross_one(std::string(w) + p + d + t + w, true);
                    ++n;
                }
    // NUL bytes, which a C string cannot carry
    cross_one(std::string("SET:DUTY=0.5\0", 13), true);
    cross_one(std::string("SET:DUTY=0\0.5", 13), true);
    cross_one(std::string("\0SET:DUTY=0.5", 13), true);
    // random mutations of valid lines
    std::mt19937_64 rng(12345);
    const char alphabet[] = "0123456789.,-=:SETDUBS_ \r\n\t\0\x80\xff";
    long m = 0;
    for (int i = 0; i < 20000; ++i) {
        const double duty = std::uniform_int_distribution<int>(0, 10000)(rng) / 10000.0;
        const double ub = std::uniform_int_distribution<int>(0, 6000)(rng) / 100.0;
        std::string line = (i % 5 == 0) ? "SET:DUTY=" + aether::encode_ascii_command(duty, ub).substr(9) : aether::encode_ascii_command(duty, ub);
        if (!line.empty() && line.back() == '\n') line.pop_back();
        const int muts = std::uniform_int_distribution<int>(0, 3)(rng);
        for (int k = 0; k < muts && !line.empty(); ++k) {
            const size_t pos = std::uniform_int_distribution<size_t>(0, line.size() - 1)(rng);
            const char ch = alphabet[std::uniform_int_distribution<size_t>(0, sizeof alphabet - 2)(rng)];
            switch (std::uniform_int_distribution<int>(0, 3)(rng)) {
                case 0: line.erase(pos, 1); break;
                case 1: line.insert(pos, 1, ch); break;
                case 2: line[pos] = ch; break;
                default: line.resize(pos); break;
            }
        }
        cross_one(line, true);
        ++m;
    }
    // long digit strings: values agree to within rounding of the last bits, accept / reject agree
    cross_one("SET:DUTY=0.12345678901234567890123,U_BUS=24.123456789012345678901", false);
    cross_one("SET:DUTY=00000000000000000000000000000000000000000000000000000000000001", false);
    std::printf("  decode cross-check: %ld systematic + %ld mutated lines, both accept %ld, both reject %ld\n", n, m, g_both_accept, g_both_reject);
    CHECK(g_both_accept > 5000);
    CHECK(g_both_reject > 5000);
}

// bytes through the framer one at a time, returns the commands that came out
std::vector<br_command> feed(br_rx& rx, const std::string& bytes) {
    std::vector<br_command> out;
    for (unsigned char b : bytes) {
        br_command c;
        if (br_rx_feed(&rx, b, &c)) out.push_back(c);
    }
    return out;
}

void test_encode_to_c() {
    std::mt19937_64 rng(777);
    br_rx rx;
    br_rx_init(&rx);
    std::vector<std::pair<double, double>> cases = {{0.0, 24.0}, {1.0, 24.0}, {0.0001, 0.0}, {0.9999, 59.99}, {0.5, 12.6}, {1e-5, 24.0}};
    for (int i = 0; i < 1000; ++i)
        cases.emplace_back(std::uniform_real_distribution<double>(0.0, 1.0)(rng), std::uniform_real_distribution<double>(0.0, 60.0)(rng));
    for (const auto& [d, u] : cases) {
        const std::string line = aether::encode_ascii_command(d, u);
        const aether::AsciiCommand ref = aether::decode_ascii_command(line);
        const auto got = feed(rx, line);
        CHECK(got.size() == 1);
        if (got.size() == 1) CHECK(got[0].duty == ref.duty && got[0].u_bus == ref.u_bus);
    }
    // no U_BUS: 24 V like the library
    const auto g = feed(rx, "SET:DUTY=0.25\n");
    CHECK(g.size() == 1 && g[0].duty == 0.25 && g[0].u_bus == 24.0);
    CHECK(rx.n_bad == 0 && rx.n_overflow == 0);
}

void test_range_refused() {
    // the decoder accepts these (it does not range check, like the library); the framer must drop them
    const char* lines[] = {"SET:DUTY=1.5\n", "SET:DUTY=2\n", "SET:DUTY=1.0001\n", "SET:DUTY=99999999999999999999999999\n",
                           "SET:DUTY=0.5,U_BUS=9999999999\n", "SET:DUTY=nan\n", "SET:DUTY=inf\n", "SET:DUTY=-0.1\n", "SET:DUTY=\n", "SET:DUTY=0.5,U_BUS=-3\n"};
    br_rx rx;
    br_rx_init(&rx);
    for (const char* l : lines) {
        CHECK(feed(rx, l).empty());
    }
    CHECK(rx.n_bad == 10 && rx.n_ok == 0);
    br_command c{};
    CHECK(br_decode_command("SET:DUTY=1.5", 12, &c) == BR_OK && c.duty == 1.5);
    CHECK(br_command_check(&c) == BR_E_RANGE);
    c.duty = std::nan("");
    CHECK(br_command_check(&c) == BR_E_RANGE);
    c.duty = 0.5;
    c.u_bus = std::nan("");
    CHECK(br_command_check(&c) == BR_E_RANGE);
    c.u_bus = INFINITY;
    CHECK(br_command_check(&c) == BR_E_RANGE);
    c.u_bus = 24.0;
    CHECK(br_command_check(&c) == BR_OK);
    // the library refuses the same duties when it encodes
    bool threw = false;
    try { aether::encode_ascii_command(1.5); } catch (const aether::ProtocolError&) { threw = true; }
    CHECK(threw);
}

// ------------------------------------------------------------------------------ telemetry
void tlm_one(double u, double i, double rpm, double t, int status) {
    char buf[BR_TLM_MAX];
    const size_t n = br_format_telemetry(buf, sizeof buf, u, i, rpm, t, static_cast<uint32_t>(status));
    const std::string c_line(buf, n);
    const std::string ref = aether::encode_ascii_telemetry(u, i, rpm, t, status);
    if (c_line != ref) {
        ++g_checks;
        ++g_failed;
        if (g_failed <= 40) std::printf("FAIL telemetry bytes: C '%s' C++ '%s'\n", printable(c_line).c_str(), printable(ref).c_str());
        return;
    }
    CHECK(true);
    if (std::isfinite(u) && std::isfinite(i) && std::isfinite(rpm) && std::isfinite(t) && u >= 0 && rpm >= 0) {
        try {
            const aether::Telemetry d = aether::decode_ascii_telemetry(c_line);
            CHECK(std::fabs(d.u_bus - u) <= 0.005 + 1e-9);
            CHECK(std::fabs(d.i_dc - i) <= 0.0005 + 1e-9);
            CHECK(std::fabs(d.rpm - rpm) <= 0.05 + 1e-9);
            CHECK(std::fabs(d.temp_c - t) <= 0.05 + 1e-9);
            CHECK(d.status == status);
        } catch (const std::exception&) {
            CHECK(!"the C++ library could not parse the line of the C formatter");
        }
    }
}

void test_telemetry() {
    // ties and values that sit just either side of a tie in binary
    const double vals[] = {0.0, 0.125, 0.375, 0.005, 0.015, 0.025, 2.675, 1.005, 0.25, 0.35, 0.45, 0.05, 0.15, 24.0, 1e-9, 12345.6789,
                           99999.95, 0.0005, 0.0015, 0.0025, 12.345, 12.355, 11.995, 11.9949999, 7.5, 0.95, 5e-324, 1e12, 4.0e15, 20.0005};
    for (double v : vals)
        for (double sgn : {1.0, -1.0}) {
            tlm_one(std::fabs(v), sgn * v, std::fabs(v), sgn * v, 0);
        }
    tlm_one(-0.0004, -0.0004, 0.0, -0.04, 3);
    tlm_one(0.0, -0.0, 0.0, -0.0, 0);
    tlm_one(12.0, -10.125, 3000.0, 85.0, 0x1FF);
    tlm_one(std::nan(""), INFINITY, -INFINITY, std::nan(""), 7);   // never sent by the bridge, still byte-identical
    std::mt19937_64 rng(2024);
    for (int k = 0; k < 20000; ++k) {
        const double u = std::uniform_real_distribution<double>(0.0, 40.0)(rng);
        const double i = std::uniform_real_distribution<double>(-20.0, 20.0)(rng);
        const double r = std::uniform_real_distribution<double>(0.0, 30000.0)(rng);
        const double t = std::uniform_real_distribution<double>(-30.0, 130.0)(rng);
        tlm_one(u, i, r, t, std::uniform_int_distribution<int>(0, 1023)(rng));
    }
    // values the bridge really produces: INA226 counts and DS18B20 counts, which sit on exact binary grids
    for (int k = 0; k < 5000; ++k) {
        const double u = br_ina226_volts(static_cast<uint16_t>(std::uniform_int_distribution<int>(0, 32767)(rng)));
        const double i = br_ina226_amps(static_cast<int16_t>(std::uniform_int_distribution<int>(-32768, 32767)(rng)), 0.002);
        const double t = br_ds18b20_c(static_cast<int16_t>(std::uniform_int_distribution<int>(-880, 2000)(rng)));
        tlm_one(u, i, br_period_to_rpm(static_cast<uint32_t>(std::uniform_int_distribution<int>(1000, 3000000)(rng)), 16e6, 1), t, 0);
    }
    // the library refuses a negative bus voltage or speed; main.c clamps both at 0 before formatting
    bool threw = false;
    try { aether::decode_ascii_telemetry("TLM:U_BUS=-0.50,I_DC=0.000,RPM=0.0,TEMP_C=20.0,STATUS=0\n"); } catch (const aether::ProtocolError&) { threw = true; }
    CHECK(threw);
    // a buffer that is too small gives 0, never an overflow
    char small[20];
    CHECK(br_format_telemetry(small, sizeof small, 12.0, 1.0, 100.0, 20.0, 0) == 0);
    char exact[BR_TLM_MAX];
    const std::string want = aether::encode_ascii_telemetry(12.0, 1.0, 100.0, 20.0, 0);
    CHECK(br_format_telemetry(exact, want.size(), 12.0, 1.0, 100.0, 20.0, 0) == want.size());
    CHECK(br_format_telemetry(exact, want.size() - 1, 12.0, 1.0, 100.0, 20.0, 0) == 0);
}

// ------------------------------------------------------------------------------ 2. framer robustness
void test_framer() {
    br_rx rx;
    br_rx_init(&rx);
    std::mt19937_64 rng(99);
    // garbage never becomes a command
    long cmds = 0;
    for (int i = 0; i < 300000; ++i) {
        br_command c;
        cmds += br_rx_feed(&rx, static_cast<uint8_t>(rng() & 0xFF), &c);
        if (rx.len > BR_LINE_MAX) { CHECK(!"line buffer overrun"); break; }
    }
    CHECK(cmds == 0);
    CHECK(rx.len <= BR_LINE_MAX);
    // printable garbage with newlines
    for (int i = 0; i < 100000; ++i) {
        br_command c;
        const char* set = "SET:DUTY=0123456789.,_BUS\n\r ";
        cmds += br_rx_feed(&rx, static_cast<uint8_t>(set[rng() % 28]), &c);
    }
    // random printable garbage can form a valid line by chance only very rarely; whatever came out must be in range
    CHECK(rx.n_ok == static_cast<uint32_t>(cmds));

    // over-long: dropped, counted once, never executed, and the next line works
    br_rx_init(&rx);
    std::string over = "SET:DUTY=0.5,U_BUS=24" + std::string(500, '0') + "\n";
    CHECK(feed(rx, over).empty());
    CHECK(rx.n_overflow == 1 && rx.n_bad == 0);
    auto g = feed(rx, "SET:DUTY=0.1\n");
    CHECK(g.size() == 1 && g[0].duty == 0.1);
    // exactly BR_LINE_MAX bytes of line is accepted (padding with trailing spaces, which strip away), one more is dropped
    std::string at = "SET:DUTY=0.5";
    at.resize(BR_LINE_MAX, ' ');
    CHECK(at.size() == BR_LINE_MAX);
    CHECK(feed(rx, at + "\n").size() == 1);
    CHECK(feed(rx, at + " \n").empty());
    CHECK(rx.n_overflow == 2);
    CHECK(ref_decode(at + " ").ok);   // the library would take it: the bridge limit is a documented difference
    // a valid line that follows an over-long one is not poisoned by it
    CHECK(feed(rx, std::string(3000, 'x') + "\nSET:DUTY=0.2\n").size() == 1);

    // split across many small chunks, any chunk size
    br_rx_init(&rx);
    std::string stream;
    std::vector<double> want;
    for (int i = 0; i < 200; ++i) {
        const double d = (i % 11) / 10.0;
        want.push_back(std::stod(aether::encode_ascii_command(d, 24.0).substr(9, 6)));
        stream += aether::encode_ascii_command(d, 24.0);
    }
    std::vector<br_command> got;
    size_t pos = 0;
    while (pos < stream.size()) {
        const size_t n = std::min<size_t>(stream.size() - pos, 1 + rng() % 7);
        for (br_command& c : feed(rx, stream.substr(pos, n))) got.push_back(c);
        pos += n;
    }
    CHECK(got.size() == want.size());
    for (size_t i = 0; i < got.size() && i < want.size(); ++i) CHECK(got[i].duty == want[i]);

    // two commands in one chunk, CR LF endings, blank lines
    br_rx_init(&rx);
    g = feed(rx, "SET:DUTY=0.1,U_BUS=12\r\nSET:DUTY=0.2\n\n\n\nSET:DUTY=0.3,U_BUS=11\r\n");
    CHECK(g.size() == 3);
    if (g.size() == 3) CHECK(g[0].duty == 0.1 && g[0].u_bus == 12.0 && g[1].duty == 0.2 && g[2].duty == 0.3 && g[2].u_bus == 11.0);
    CHECK(rx.n_bad == 0);
    // a lone CR LF is a malformed line in the library too: dropped and counted
    CHECK(feed(rx, "\r\n").empty() && rx.n_bad == 1);
    CHECK(!ref_decode("\r").ok);
    // non-ASCII bytes and NUL inside a line
    CHECK(feed(rx, std::string("SET:DUTY=0.5\xff\n")).empty());
    CHECK(feed(rx, std::string("SE\0T:DUTY=0.5\n", 14)).empty());
    CHECK(feed(rx, "SET:DUTY=0.5\n").size() == 1);
}

// ------------------------------------------------------------------------------ 3. supervisor scenarios
struct Rig {
    br_config c;
    br_sup s;
    br_cmd cmd;
    br_meas m;
    uint32_t now = 0;
    Rig(uint32_t start = 0, uint32_t boot_bits = 0) {
        br_config_default(&c);
        br_sup_init(&s, boot_bits);
        std::memset(&cmd, 0, sizeof cmd);
        m = good();
        now = start;
    }
    static br_meas good() {
        br_meas m{};
        m.u_bus_v = 12.0;
        m.i_dc_a = 0.5;
        m.rpm = 3000.0;
        m.temp_c = 30.0;
        m.ina_ok = 1;
        m.temp_age_ms = 100;
        return m;
    }
    void send(double duty) {
        cmd.seq++;
        cmd.t_ms = now;
        cmd.duty = duty;
        cmd.u_bus_v = 24.0;
    }
    void tick(int n = 1) {
        for (int i = 0; i < n; ++i) {
            now += 10;
            br_sup_step(&s, &c, now, &cmd, &m);
        }
    }
    // one command per 100 ms for `ms` milliseconds
    void run(double duty, int ms) {
        for (int t = 0; t < ms; t += 100) { send(duty); tick(10); }
    }
    void arm() {
        run(0.0, 100);                                     // the arming command
        run(0.0, static_cast<int>(c.arm_hold_ms) + 200);   // hold, keep the link fresh
    }
};

void test_supervisor() {
    // no command at power-up means 0 forever
    {
        Rig r;
        r.tick(3000);
        CHECK(r.s.state == BR_DISARMED && r.s.out == 0.0 && r.s.status == 0);
    }
    // a command with duty > 0 does not arm: output 0, NOT_ARMED reported
    {
        Rig r;
        r.run(0.2, 3000);
        CHECK(r.s.state == BR_DISARMED && r.s.out == 0.0 && r.s.status == BR_ST_NOT_ARMED);
        r.run(0.0001, 1000);
        CHECK(r.s.state == BR_DISARMED && r.s.out == 0.0);   // not exactly 0: no arming
        // duty exactly 0 arms, the output stays 0 during the hold
        r.send(0.0);
        r.tick();
        CHECK(r.s.state == BR_ARMING && r.s.out == 0.0 && r.s.status == 0);
        r.run(0.2, 500);
        CHECK(r.s.state == BR_ARMING && r.s.out == 0.0 && r.s.status == BR_ST_NOT_ARMED);
        r.run(0.2, 1000);
        CHECK(r.s.state == BR_RUNNING && r.s.out > 0.0 && r.s.status == 0);
    }
    // the rise limit: a jump to 0.3 climbs by at most rise_step per tick and takes 60 ticks
    {
        Rig r;
        r.arm();
        CHECK(r.s.state == BR_RUNNING && r.s.out == 0.0);
        double prev = 0.0;
        int ticks = 0;
        while (r.s.out < r.c.duty_max && ticks < 1000) {
            if (ticks % 10 == 0) r.send(1.0);
            r.tick();
            CHECK(r.s.out - prev <= r.c.rise_step + 1e-12);
            prev = r.s.out;
            ++ticks;
        }
        CHECK(r.s.out == r.c.duty_max);                   // the hard maximum, although 1.0 was commanded
        CHECK(ticks == 60 || ticks == 61);   // 0.3 / 0.005 steps, the last one may need a tick more through rounding
        r.run(1.0, 2000);
        CHECK(r.s.out == r.c.duty_max && r.s.status == BR_ST_DUTY_LIMITED);   // 1.0 was commanded: held at the maximum and reported
        // ramp-down: a command of 0 never steps straight to 0
        int n = 0;
        prev = r.s.out;
        while (r.s.out > 0.0 && n < 1000) {
            if (n % 10 == 0) r.send(0.0);
            r.tick();
            CHECK(prev - r.s.out <= r.c.fall_step + 1e-12);
            CHECK(prev - r.s.out > 0.0);
            prev = r.s.out;
            ++n;
        }
        CHECK((n == 30 || n == 31) && r.s.state == BR_RUNNING);
    }
    // timeout: no command for cmd_timeout_ms forces throttle 0, by the ramp, and disarms
    {
        Rig r;
        r.arm();
        r.run(0.2, 2000);
        CHECK(r.s.out == 0.2);
        int ticks = 0;
        bool disarmed_at = false;
        while (r.s.out > 0.0 && ticks < 2000) {
            r.tick();
            ++ticks;
            if (r.s.state == BR_DISARMED && !disarmed_at) {
                disarmed_at = true;
                CHECK(ticks >= 40 && ticks <= 42);   // 500 ms after the last command, which was 100 ms old when the counting began
            }
        }
        CHECK(r.s.out == 0.0 && r.s.state == BR_DISARMED && (r.s.status & BR_ST_LINK_TIMEOUT));
        // a fresh command with duty > 0 after the timeout does not move the motor
        r.run(0.2, 1000);
        CHECK(r.s.out == 0.0 && (r.s.status & BR_ST_NOT_ARMED));
        r.arm();
        CHECK(r.s.state == BR_RUNNING && r.s.status == 0);
    }
    // a command that is repeated is not new: after a trip a stale duty-0 command does not re-arm
    {
        Rig r;
        r.arm();
        r.run(0.2, 1000);
        r.m.i_dc_a = 6.0;
        r.send(0.0);
        r.tick();
        CHECK(r.s.state == BR_TRIPPED);
        r.m.i_dc_a = 0.5;
        r.tick(500);                                   // the same duty-0 command is old and stale
        CHECK(r.s.state == BR_TRIPPED && r.s.out == 0.0);
    }

    // each trip cause: trips, latches, reports its bit, ramps down at the fast rate, needs a fresh duty-0 command
    // idle_trips: false for undervoltage, which is only a cause while a throttle is applied (the DC switch is open at rest)
    struct Cause { const char* name; uint32_t bit; void (*apply)(br_meas&); void (*clear)(br_meas&); bool idle_trips; };
    const Cause causes[] = {
        {"overcurrent", BR_ST_OVERCURRENT, [](br_meas& m) { m.i_dc_a = 4.5; }, [](br_meas& m) { m.i_dc_a = 0.5; }, true},
        {"regeneration current", BR_ST_OVERCURRENT, [](br_meas& m) { m.i_dc_a = -4.5; }, [](br_meas& m) { m.i_dc_a = 0.5; }, true},
        {"current is nan", BR_ST_OVERCURRENT, [](br_meas& m) { m.i_dc_a = std::nan(""); }, [](br_meas& m) { m.i_dc_a = 0.5; }, true},
        {"overvoltage", BR_ST_OVERVOLTAGE, [](br_meas& m) { m.u_bus_v = 14.0; }, [](br_meas& m) { m.u_bus_v = 12.0; }, true},
        {"undervoltage", BR_ST_UNDERVOLTAGE, [](br_meas& m) { m.u_bus_v = 8.0; }, [](br_meas& m) { m.u_bus_v = 12.0; }, false},
        {"overtemperature", BR_ST_OVERTEMP, [](br_meas& m) { m.temp_c = 85.0; }, [](br_meas& m) { m.temp_c = 30.0; }, true},
        {"temperature is nan", BR_ST_OVERTEMP, [](br_meas& m) { m.temp_c = std::nan(""); }, [](br_meas& m) { m.temp_c = 30.0; }, true},
        {"temperature stale", BR_ST_SENSOR_TEMP, [](br_meas& m) { m.temp_age_ms = 5000; }, [](br_meas& m) { m.temp_age_ms = 100; }, true},
        {"temperature never read", BR_ST_SENSOR_TEMP, [](br_meas& m) { m.temp_age_ms = 0xFFFFFFFFu; }, [](br_meas& m) { m.temp_age_ms = 100; }, true},
        {"power sensor read failure", BR_ST_SENSOR_POWER, [](br_meas& m) { m.ina_ok = 0; }, [](br_meas& m) { m.ina_ok = 1; }, true},
        {"overspeed", BR_ST_OVERSPEED, [](br_meas& m) { m.rpm = 9000.0; }, [](br_meas& m) { m.rpm = 3000.0; }, true},
    };
    for (const Cause& cz : causes) {
        Rig r;
        r.arm();
        r.run(0.3, 2000);
        CHECK(r.s.out == 0.3 && r.s.state == BR_RUNNING);
        cz.apply(r.m);
        r.send(0.3);
        r.tick(r.c.sensor_fail_ticks);   // enough ticks for the debounced sensor failure too
        CHECK(r.s.state == BR_TRIPPED);
        CHECK((r.s.status & cz.bit) == cz.bit);
        CHECK(r.s.status != 0);
        // ramps down at the trip rate, never faster, and is at 0 within the ramp time
        double prev = r.s.out;
        int n = 0;
        while (r.s.out > 0.0 && n < 100) {
            r.send(0.3);   // the PC keeps asking for full throttle
            r.tick();
            CHECK(prev - r.s.out <= r.c.fall_step_trip + 1e-12);
            prev = r.s.out;
            ++n;
        }
        CHECK(r.s.out == 0.0);
        CHECK(n <= static_cast<int>(std::ceil(r.c.duty_max / r.c.fall_step_trip)) + 1);
        // latched: the cause is still there, the PC asks for duty 0, nothing re-arms
        if (!cz.idle_trips) {
            // the bus is low but the output is 0: re-arming is allowed, the first throttle trips again
            r.run(0.0, 1500);
            CHECK(r.s.state == BR_RUNNING && r.s.out == 0.0);
            r.run(0.3, 300);
            CHECK(r.s.state == BR_TRIPPED && (r.s.status & cz.bit) && r.s.out < 0.05);
            continue;
        }
        r.run(0.0, 500);
        CHECK(r.s.state == BR_TRIPPED && r.s.out == 0.0 && (r.s.status & cz.bit));
        // cause gone, but no new command: still latched
        cz.clear(r.m);
        r.tick(100);
        CHECK(r.s.state == BR_TRIPPED && (r.s.status & cz.bit));
        // a new command that is not duty 0 does not re-arm
        r.send(0.1);
        r.tick();
        CHECK(r.s.state == BR_TRIPPED && r.s.out == 0.0);
        // a fresh duty-0 command re-arms, status clears
        r.send(0.0);
        r.tick();
        CHECK(r.s.state == BR_ARMING && r.s.status == 0 && r.s.out == 0.0);
        r.run(0.0, 1500);
        CHECK(r.s.state == BR_RUNNING && r.s.status == 0);
        r.run(0.1, 1000);
        CHECK(r.s.out == 0.1);
    }

    // a single INA226 failure (below sensor_fail_ticks) does not trip but also does not allow a rise
    {
        Rig r;
        r.arm();
        r.send(0.3);
        r.tick(5);
        const double before = r.s.out;
        r.m.ina_ok = 0;
        r.send(0.3);
        r.tick(r.c.sensor_fail_ticks - 1);
        CHECK(r.s.state == BR_RUNNING && r.s.out == before);
        r.m.ina_ok = 1;
        r.tick();
        CHECK(r.s.state == BR_RUNNING && r.s.out > before);
        // the failures must be consecutive
        r.m.ina_ok = 0; r.tick(2); r.m.ina_ok = 1; r.tick(); r.m.ina_ok = 0; r.tick(2);
        CHECK(r.s.state == BR_RUNNING);
    }
    // undervoltage only matters while a throttle is applied: the DC switch may be open at rest
    {
        Rig r;
        r.m.u_bus_v = 0.0;
        r.arm();
        r.run(0.0, 5000);
        CHECK(r.s.state == BR_RUNNING && r.s.status == 0 && r.s.out == 0.0);
        r.send(0.2);
        r.tick(3);                                   // out > 0 with a dead bus
        CHECK(r.s.state == BR_TRIPPED && (r.s.status & BR_ST_UNDERVOLTAGE));
    }
    // overvoltage trips at rest too (a regeneration spike or the wrong supply)
    {
        Rig r;
        r.m.u_bus_v = 20.0;
        r.tick();
        CHECK(r.s.state == BR_TRIPPED && (r.s.status & BR_ST_OVERVOLTAGE) && r.s.out == 0.0);
    }
    // power-up with no sensors: latched at once, the first duty-0 command after the sensors work arms
    {
        Rig r;
        r.m.temp_age_ms = 0xFFFFFFFFu;
        r.m.ina_ok = 0;
        r.run(0.0, 500);
        CHECK(r.s.state == BR_TRIPPED && (r.s.status & BR_ST_SENSOR_TEMP) && (r.s.status & BR_ST_SENSOR_POWER) && r.s.out == 0.0);
        r.m = Rig::good();
        r.run(0.0, 200);
        CHECK(r.s.state == BR_ARMING || r.s.state == BR_RUNNING);
    }
    // a watchdog reset is reported until the next arming
    {
        Rig r(0, BR_ST_WDG_RESET);
        CHECK(r.s.status == BR_ST_WDG_RESET && r.s.out == 0.0);
        r.tick();
        CHECK(r.s.status == BR_ST_WDG_RESET);
        r.send(0.0);
        r.tick();
        CHECK(r.s.status == 0 && r.s.state == BR_ARMING);
    }
    // the hard maximum with another configuration, and a lowered maximum while running
    {
        Rig r;
        r.c.duty_max = 0.5;
        r.arm();
        r.run(1.0, 5000);
        CHECK(r.s.out == 0.5);
        r.c.duty_max = 0.2;
        r.send(1.0);
        r.tick();
        CHECK(r.s.out == 0.2);
        r.c.duty_max = 7.0;   // a broken configuration means no throttle at all
        r.tick(5);
        CHECK(r.s.out == 0.0 || r.s.out <= 0.2);
        Rig q;
        q.c.duty_max = 7.0;
        q.arm();
        q.run(1.0, 2000);
        CHECK(q.s.out == 0.0);
    }
    // nan duty in the command struct (the framer cannot produce it): output never becomes nan
    {
        Rig r;
        r.arm();
        r.run(0.2, 1000);
        r.cmd.duty = std::nan("");
        r.cmd.seq++;
        r.cmd.t_ms = r.now;
        r.tick(50);
        CHECK(!std::isnan(r.s.out) && r.s.out == 0.0);
    }
    // time wraps: arm hold and timeout work across 2^32 ms
    {
        Rig r(0xFFFFFE00u);
        r.arm();
        r.run(0.2, 1000);
        CHECK(r.s.state == BR_RUNNING && r.s.out == 0.2);
        r.tick(60);
        CHECK(r.s.state == BR_DISARMED);
    }
    // broken step sizes fail safe
    {
        Rig r;
        r.c.fall_step = 0.0;
        r.arm();
        r.run(0.2, 1000);
        CHECK(r.s.out == 0.2);
        r.send(0.0);
        r.tick();
        CHECK(r.s.out == 0.0);   // instant, not stuck
        Rig q;
        q.c.rise_step = std::nan("");
        q.arm();
        q.run(0.2, 1000);
        CHECK(q.s.out == 0.0);
    }
}

// ------------------------------------------------------------------------------ 3b. bit 1024, duty limited
void test_duty_limited() {
    // RUNNING and the last valid command above duty_max: output held at duty_max, state RUNNING, bit 1024, nothing latched
    Rig r;
    r.arm();
    r.run(0.5, 1000);
    CHECK(r.s.state == BR_RUNNING && r.s.out == r.c.duty_max && r.s.status == BR_ST_DUTY_LIMITED);
    r.run(1.0, 500);
    CHECK(r.s.state == BR_RUNNING && r.s.out == r.c.duty_max && r.s.status == BR_ST_DUTY_LIMITED);
    // a command exactly at the limit is not limited, and the bit clears in the very next tick
    r.send(0.3);
    r.tick();
    CHECK(r.s.status == 0 && r.s.state == BR_RUNNING);
    r.send(0.31);
    r.tick();
    CHECK(r.s.status == BR_ST_DUTY_LIMITED);
    r.send(0.2);
    r.tick();
    CHECK(r.s.status == 0);                                   // cleared as soon as a command within the limit arrives
    r.send(0.0);
    r.tick();
    CHECK(r.s.status == 0 && r.s.state == BR_RUNNING);
    // not RUNNING: the bit is never set (NOT_ARMED says it instead)
    Rig q;
    q.run(0.9, 500);
    CHECK(q.s.state == BR_DISARMED && q.s.status == BR_ST_NOT_ARMED);
    q.send(0.0);
    q.tick();
    q.send(0.9);
    q.tick();
    CHECK(q.s.state == BR_ARMING && q.s.status == BR_ST_NOT_ARMED);
    // a trip while limited: the trip ramps the output down, the bit goes (state is TRIPPED), the trip bit stays
    r.send(0.9);
    r.tick();
    CHECK(r.s.status == BR_ST_DUTY_LIMITED);
    r.m.i_dc_a = 9.0;
    r.send(0.9);
    r.tick();
    CHECK(r.s.state == BR_TRIPPED && r.s.status == BR_ST_OVERCURRENT);
    // a link timeout while limited: the bit goes, LINK_TIMEOUT and NOT_ARMED report it
    Rig t;
    t.arm();
    t.run(1.0, 1000);
    CHECK(t.s.status == BR_ST_DUTY_LIMITED);
    t.tick(60);
    CHECK(t.s.state == BR_DISARMED && t.s.status == (BR_ST_LINK_TIMEOUT | BR_ST_NOT_ARMED));
    // another maximum
    Rig u;
    u.c.duty_max = 0.5;
    u.arm();
    u.run(0.5, 1000);
    CHECK(u.s.status == 0 && u.s.out == 0.5);
    u.run(0.6, 1000);
    CHECK(u.s.status == BR_ST_DUTY_LIMITED && u.s.out == 0.5);
}

// ------------------------------------------------------------------------------ 3c. the whole bridge (br_bridge), as the PC simulation uses it
struct Sim {
    br_bridge b;
    uint32_t now;
    br_inputs in;
    std::vector<std::string> replies;
    long ticks = 0;
    explicit Sim(uint32_t start = 0) : now(start) {
        br_bridge_init(&b, 0, 16.0);
        in = {1, 12.0, 0.5, 0, 25.0, 0.0};
    }
    int feed(const std::string& bytes) {
        int n = 0;
        for (unsigned char c : bytes) n += br_bridge_feed(&b, c, now);
        return n;
    }
    void tick(int n = 1) {
        for (int i = 0; i < n; ++i) {
            now += 10;
            ++ticks;
            in.temp_new = (ticks % 100 == 1);   // the DS18B20 delivers about once a second
            br_bridge_tick(&b, now, &in);
            char buf[BR_TLM_MAX];
            for (size_t k; (k = br_bridge_reply(&b, buf, sizeof buf)) > 0;) replies.emplace_back(buf, k);
        }
    }
    // one command per 100 ms for ms milliseconds
    void run(double duty, int ms) {
        for (int t = 0; t < ms; t += 100) { feed(aether::encode_ascii_command(duty, 12.0)); tick(10); }
    }
    void arm() { run(0.0, 100); run(0.0, static_cast<int>(b.cfg.arm_hold_ms) + 200); }
};

void test_bridge_path() {
    // power-up: first command, one answer, byte exact with the library
    {
        Sim s;
        CHECK(s.b.sup.state == BR_DISARMED && s.b.sup.out == 0.0 && s.b.pulse_ticks == 16000);   // throttle 0 pulse: 1000 us x 16
        CHECK(s.feed("SET:DUTY=0.0000,U_BUS=24.00\n") == 1);
        CHECK(s.replies.empty());                    // answered at the next tick, not before
        s.tick();
        CHECK(s.replies.size() == 1);
        if (s.replies.size() == 1) CHECK(s.replies[0] == aether::encode_ascii_telemetry(12.0, 0.5, 0.0, 25.0, 0));
        CHECK(s.b.sup.state == BR_ARMING);
        s.tick(200);
        CHECK(s.replies.size() == 1);                // no command, no answer
    }
    // no sensors at all: STATUS 48 (16 + 32), the value of the bring-up document
    {
        Sim s;
        s.feed("SET:DUTY=0.0000,U_BUS=24.00\n");
        br_inputs none{};
        for (int i = 1; i <= 5; ++i) br_bridge_tick(&s.b, static_cast<uint32_t>(10 * i), &none);
        char buf[BR_TLM_MAX];
        const size_t n = br_bridge_reply(&s.b, buf, sizeof buf);
        CHECK(n > 0 && std::string(buf, n) == "TLM:U_BUS=0.00,I_DC=0.000,RPM=0.0,TEMP_C=0.0,STATUS=48\n");
        CHECK(s.b.sup.state == BR_TRIPPED && s.b.pulse_ticks == 16000);
    }
    // arm, ramp, held at the maximum and reported, pulse widths as in the bring-up document
    {
        Sim s;
        s.arm();
        CHECK(s.b.sup.state == BR_RUNNING && s.b.pulse_ticks == 16000);
        s.run(0.1, 1000);
        CHECK(s.b.sup.out == 0.1 && s.b.pulse_ticks == 17600);                // 1100 us x 16
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).status == 0);
        s.run(1.0, 2000);
        CHECK(s.b.sup.out == s.b.cfg.duty_max && s.b.pulse_ticks == 20800);   // 1300 us x 16
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).status == BR_ST_DUTY_LIMITED);
        CHECK(s.replies.back() == aether::encode_ascii_telemetry(12.0, 0.5, 0.0, 25.0, 1024));
        // the commanded 1.0 is NOT what the motor got: the PC sees a non-zero status and stops
        s.run(0.2, 500);
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).status == 0);
        // the link goes away: the pulse comes down and stays at the throttle 0 pulse
        const size_t before = s.replies.size();
        s.tick(200);
        CHECK(s.replies.size() == before && s.b.pulse_ticks == 16000 && s.b.sup.state == BR_DISARMED);
    }
    // several commands in one chunk: one answer each, up to BR_MAX_PENDING, the rest counted as dropped
    {
        Sim s;
        std::string chunk;
        for (int i = 0; i < 3; ++i) chunk += "SET:DUTY=0.0000,U_BUS=12.00\r\n";
        CHECK(s.feed(chunk) == 3);
        s.tick();
        CHECK(s.replies.size() == 3);
        chunk.clear();
        for (int i = 0; i < 12; ++i) chunk += "SET:DUTY=0.0000\n";
        CHECK(s.feed(chunk) == 12);
        s.tick();
        CHECK(s.replies.size() == 3 + BR_MAX_PENDING && s.b.reply_dropped == 12 - BR_MAX_PENDING);
    }
    // bad lines get no answer
    {
        Sim s;
        CHECK(s.feed("hello\nSET:DUTY=2\nSET:DUTY=\n\n") == 0);
        s.tick(5);
        CHECK(s.replies.empty() && s.b.rx.n_bad == 3);
    }
    // values that the protocol cannot carry are written as 0: negative bus voltage, nan current; the library still parses the line
    {
        Sim s;
        s.arm();
        s.in.u_bus_v = -0.4;
        s.in.i_dc_a = std::nan("");
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        const aether::Telemetry t = aether::decode_ascii_telemetry(s.replies.back());
        CHECK(t.u_bus == 0.0 && t.i_dc == 0.0 && (t.status & BR_ST_OVERCURRENT));
    }
    // speed through the bridge: edges every 160000 counts of the 16 MHz timer are 6000 rpm
    {
        Sim s;
        s.arm();
        uint32_t ts = 1000;
        for (int i = 0; i < 5; ++i) { ts += 160000; br_speed_edge(&s.b.spd, &s.b.cfg, ts); }
        s.in.rpm = br_speed_rpm(&s.b.spd, &s.b.cfg, ts + 100);
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        CHECK(std::fabs(aether::decode_ascii_telemetry(s.replies.back()).rpm - 6000.0) < 0.06);
        s.in.rpm = 20000.0;   // above rpm_max: trips
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).status & BR_ST_OVERSPEED);
    }
    // time wraps
    {
        Sim s(0xFFFFFF00u);
        s.arm();
        s.run(0.2, 1000);
        CHECK(s.b.sup.state == BR_RUNNING && s.b.sup.out == 0.2 && s.b.pulse_ticks == 19200);
    }
}

// the same path with random bytes, random sensors and faults: every answer parses, the pulse stays inside its limits
void test_bridge_random() {
    std::mt19937_64 rng(4242);
    auto u01 = [&] { return std::uniform_real_distribution<double>(0.0, 1.0)(rng); };
    long answers = 0, commands = 0, pulses_over_zero = 0, limited = 0;
    for (int q = 0; q < 100; ++q) {
        Sim s(static_cast<uint32_t>(rng()));
        int fault_left = 0, fault_kind = 0, silence = 0;
        for (int t = 0; t < 3000; ++t) {
            // bytes: valid commands, some garbage, split at random
            std::string bytes;
            if (silence > 0) --silence;
            else {
                if (u01() < 0.004) silence = 1 + static_cast<int>(rng() % 90);
                if (u01() < 0.3) {
                    const double pick = u01();
                    const double d = pick < 0.3 ? 0.0 : pick < 0.6 ? u01() : u01() * s.b.cfg.duty_max;
                    bytes = aether::encode_ascii_command(d, 12.0);
                }
                if (u01() < 0.02) bytes += std::string(1 + rng() % 90, static_cast<char>(rng() & 0xFF)) + "\n";
            }
            for (size_t i = 0; i < bytes.size();) {
                const size_t n = std::min<size_t>(bytes.size() - i, 1 + rng() % 9);
                commands += s.feed(bytes.substr(i, n));
                i += n;
            }
            s.in = {1, 12.0, 0.5 + 0.1 * u01(), 0, 25.0, 3000.0};
            if (fault_left == 0 && u01() < 0.004) { fault_kind = static_cast<int>(rng() % 6); fault_left = 1 + static_cast<int>(rng() % 25); }
            if (fault_left > 0) {
                --fault_left;
                if (fault_kind == 0) s.in.i_dc_a = 6.0;
                else if (fault_kind == 1) s.in.u_bus_v = -2.0;     // the protocol cannot carry it
                else if (fault_kind == 2) { s.in.ina_ok = 0; s.in.u_bus_v = 99.0; s.in.i_dc_a = 99.0; }   // junk that must never be reported
                else if (fault_kind == 3) s.in.rpm = 12000.0;
                else if (fault_kind == 4) s.in.i_dc_a = std::nan("");
                else s.in.u_bus_v = 15.0;
            }
            const size_t before = s.replies.size();
            const uint32_t pending_before = s.b.pending;
            s.tick();
            CHECK(s.b.pending == 0);
            const size_t got = s.replies.size() - before;
            CHECK(got == pending_before);                          // one answer per queued command
            answers += static_cast<long>(got);
            for (size_t k = before; k < s.replies.size(); ++k) {
                try {
                    const aether::Telemetry tm = aether::decode_ascii_telemetry(s.replies[k]);
                    CHECK(tm.status == static_cast<int>(s.b.sup.status));
                    CHECK(tm.u_bus >= 0.0 && tm.rpm >= 0.0);
                    CHECK(tm.u_bus < 50.0 && std::fabs(tm.i_dc) < 50.0);
                } catch (const std::exception&) {
                    CHECK(!"the library could not parse a line of the bridge");
                }
            }
            // pulse inside [throttle 0 pulse, pulse of duty_max], and the same as the conversion of the output
            const uint32_t hi = br_duty_to_ticks(s.b.cfg.duty_max, 1000, 2000, 16.0);
            CHECK(s.b.pulse_ticks >= 16000 && s.b.pulse_ticks <= hi);
            CHECK(s.b.pulse_ticks == br_duty_to_ticks(s.b.sup.out, 1000, 2000, 16.0));
            if (s.b.pulse_ticks > 16000) ++pulses_over_zero;
            if (s.b.sup.status & BR_ST_DUTY_LIMITED) { ++limited; CHECK(s.b.sup.state == BR_RUNNING && s.b.cmd.duty > s.b.cfg.duty_max); }
            ++g_random_steps;
        }
    }
    std::printf("  bridge path: %ld commands, %ld answers, %ld ticks with the pulse above throttle 0, %ld ticks with bit 1024\n", commands, answers, pulses_over_zero, limited);
    CHECK(answers > 20000 && pulses_over_zero > 20000 && limited > 1000);
}

// ------------------------------------------------------------------------------ 3d. DC motor profile (bench v0)
br_adc_raw raw_counts(uint32_t bus, uint32_t cur, uint32_t emf, uint32_t n_on = 50, uint32_t n_off = 50) {
    br_adc_raw r{};
    r.n_on = n_on;
    r.sum_bus = bus * n_on;
    r.sum_cur = cur * n_on;
    r.n_off = n_off;
    r.sum_emf = emf * n_off;
    return r;
}

void test_dc_conversions() {
    br_config d;
    br_config_default_dcmotor(&d);
    CHECK(d.profile == BR_PROFILE_DCMOTOR && d.temp_sensor_present == 0 && d.speed_source == BR_SPEED_BACKEMF);
    CHECK(d.ke_v_s_per_rad == 0.0);                                  // not set: no invented speed
    CHECK(d.shunt_ohm == 1.0 && d.pwm_hz == 20000.0 && d.vref_v == 3.3 && d.bus_divider == 3.0 && d.emf_divider == 3.0);
    CHECK(d.i_max_a * d.shunt_ohm <= 0.2 + 1e-12);                   // the ground shift rule of BRIDGE.md: I_max * R_shunt <= 0.2 V (TB6612 inputs: -0.2 V at most)
    CHECK(d.v_max_v > d.v_min_v && d.v_max_v < 3.3 * d.bus_divider); // the over-voltage limit is inside the ADC range
    br_config e;
    br_config_default(&e);
    CHECK(e.profile == BR_PROFILE_ESC && e.temp_sensor_present == 1 && e.speed_source == BR_SPEED_EDGES);

    // counts to volts: 4095 counts are vref, 1365 counts are a third of it
    CHECK(br_adc_volts(0.0, 3.3) == 0.0);
    CHECK(std::fabs(br_adc_volts(4095.0, 3.3) - 3.3) < 1e-12);
    CHECK(std::fabs(br_adc_volts(1365.0, 3.3) - 1.1) < 1e-12);       // 4095 / 3 = 1365
    // bus: 1.1 V at the pin through a divider of 3 is 3.3 V; the offset is taken off before the ratio
    CHECK(std::fabs(br_dc_bus_v(1365.0, &d) - 3.3) < 1e-12);
    d.bus_offset_v = 0.1;
    CHECK(std::fabs(br_dc_bus_v(1365.0, &d) - 3.0) < 1e-12);         // (1.1 - 0.1) * 3
    d.bus_offset_v = 0.0;
    // current: 819 counts are 0.66 V (4095 / 5 = 819: 3.3 / 5), over 1 ohm that is 0.66 A, over 0.5 ohm 1.32 A
    CHECK(std::fabs(br_dc_current_a(819.0, &d) - 0.66) < 1e-12);
    d.shunt_ohm = 0.5;
    CHECK(std::fabs(br_dc_current_a(819.0, &d) - 1.32) < 1e-12);
    d.shunt_ohm = 1.0;
    d.i_offset_v = 0.02;
    CHECK(std::fabs(br_dc_current_a(819.0, &d) - 0.64) < 1e-12);     // (0.66 - 0.02) / 1
    d.i_offset_v = 0.0;
    // motor terminal: 2730 counts are 2.2 V at the pin, 6.6 V at the terminal; the offset is added after
    CHECK(std::fabs(br_dc_motor_v(2730.0, &d) - 6.6) < 1e-12);
    d.emf_offset_v = 0.5;
    CHECK(std::fabs(br_dc_motor_v(2730.0, &d) - 7.1) < 1e-12);
    d.emf_offset_v = 0.0;
    // rpm = emf / ke * 60 / (2 pi): 3 V at ke 0.005 is 600 rad/s, 600 * 60 / 6.2831853 = 5729.5780 rpm; 0.5 V and 0.005 is 100 rad/s = 954.9297 rpm
    CHECK(std::fabs(br_emf_to_rpm(3.0, 0.005) - 5729.5779513) < 1e-6);
    CHECK(std::fabs(br_emf_to_rpm(0.5, 0.005) - 954.92965855) < 1e-6);
    CHECK(br_emf_to_rpm(3.0, 0.0) == 0.0);                           // ke not set
    CHECK(br_emf_to_rpm(3.0, -0.005) == 0.0 && br_emf_to_rpm(3.0, std::nan("")) == 0.0);
    CHECK(br_emf_to_rpm(-1.0, 0.005) == 0.0 && br_emf_to_rpm(0.0, 0.005) == 0.0 && br_emf_to_rpm(std::nan(""), 0.005) == 0.0);
    // PWM: 16 MHz / 20 kHz = 800 ticks; compare = duty * period
    CHECK(br_pwm_period_ticks(&d) == 800);
    d.pwm_hz = 1000.0;
    CHECK(br_pwm_period_ticks(&d) == 16000);
    d.pwm_hz = 0.0;
    CHECK(br_pwm_period_ticks(&d) == 800);                           // a broken knob falls back to 20 kHz
    CHECK(br_duty_to_compare(0.5, 800) == 400 && br_duty_to_compare(0.25, 800) == 200 && br_duty_to_compare(1.0, 800) == 800);
    CHECK(br_duty_to_compare(1.5, 800) == 800 && br_duty_to_compare(-0.1, 800) == 0 && br_duty_to_compare(std::nan(""), 800) == 0);
    CHECK(br_duty_to_compare(0.0, 800) == 0 && br_duty_to_compare(0.0004, 800) == 0 && br_duty_to_compare(0.001, 800) == 1);
}

void test_dc_outputs() {
    br_config c;
    br_config_default_dcmotor(&c);
    br_dc_levels lv;
    // every family: rest levels are all 0, so floating or reset outputs and the rest state agree
    for (int fam = 0; fam < 4; ++fam) {
        br_dc_driver_preset(&c, fam);
        CHECK(c.dir1_rest == 0 && c.dir2_rest == 0 && c.en_rest == 0);
        CHECK(c.driver_coasts == (fam == BR_DRV_L9110 ? 0 : 1));   // the L9110 data sheet has no high-impedance state: it brakes
        br_dc_outputs(&c, 0, &lv);
        CHECK(lv.pwm_active == 0 && lv.dir1 == 0 && lv.dir2 == 0 && lv.en == 0);   // undriven
    }
    // running levels per family: dir1, dir2, en
    const unsigned want[4][3] = {{0, 0, 1},    // DRV8833: PWM -> IN1, dir1 -> IN2 low, en -> nSLEEP high
                                 {0, 0, 0},    // L9110:   PWM -> A-IA, dir1 -> A-IB low
                                 {1, 0, 0},    // L298N:   PWM -> ENA, dir1 -> IN1 high, dir2 -> IN2 low
                                 {0, 1, 1}};   // TB6612:  PWM -> AIN1, dir1 -> AIN2 low, dir2 -> PWMA high, en -> STBY high
    for (int fam = 0; fam < 4; ++fam) {
        br_dc_driver_preset(&c, fam);
        br_dc_outputs(&c, 1, &lv);
        CHECK(lv.pwm_active == 1 && lv.dir1 == want[fam][0] && lv.dir2 == want[fam][1] && lv.en == want[fam][2]);
    }
    // a rest level above 1 in the configuration is still a level of 0 or 1
    c.dir1_rest = 7;
    br_dc_outputs(&c, 0, &lv);
    CHECK(lv.dir1 == 1);
}

void test_supervisor_no_temperature_sensor() {
    // temp_sensor_present = 0: no temperature trip, no temperature sensor bit, whatever the temperature inputs say; the rest still trips
    {
        Rig r;
        r.c.temp_sensor_present = 0;
        r.m.temp_age_ms = 0xFFFFFFFFu;   // never read
        r.m.temp_c = 500.0;
        r.arm();
        r.run(0.3, 3000);
        CHECK(r.s.state == BR_RUNNING && r.s.status == 0 && r.s.out == 0.3);
        r.m.temp_c = std::nan("");
        r.run(0.3, 1000);
        CHECK(r.s.state == BR_RUNNING && r.s.status == 0);
        r.m.temp_age_ms = 90000;
        r.run(0.3, 1000);
        CHECK(r.s.state == BR_RUNNING && r.s.status == 0);
    }
    // and on power-up the bridge is not tripped by the missing sensor
    {
        Rig r;
        r.c.temp_sensor_present = 0;
        r.m.temp_age_ms = 0xFFFFFFFFu;
        r.run(0.0, 300);
        CHECK(r.s.state == BR_ARMING || r.s.state == BR_DISARMED);
        CHECK(r.s.status == 0);
    }
    // the other causes still trip, with their own bits
    struct Case { uint32_t bit; void (*apply)(br_meas&); };
    const Case cases[] = {
        {BR_ST_OVERCURRENT, [](br_meas& m) { m.i_dc_a = 4.5; }},
        {BR_ST_OVERVOLTAGE, [](br_meas& m) { m.u_bus_v = 14.0; }},
        {BR_ST_UNDERVOLTAGE, [](br_meas& m) { m.u_bus_v = 8.0; }},
        {BR_ST_SENSOR_POWER, [](br_meas& m) { m.ina_ok = 0; }},
        {BR_ST_OVERSPEED, [](br_meas& m) { m.rpm = 9000.0; }},
    };
    for (const Case& cs : cases) {
        Rig r;
        r.c.temp_sensor_present = 0;
        r.m.temp_age_ms = 0xFFFFFFFFu;
        r.arm();
        r.run(0.3, 2000);
        cs.apply(r.m);
        r.send(0.3);
        r.tick(r.c.sensor_fail_ticks);
        CHECK(r.s.state == BR_TRIPPED && r.s.status == cs.bit);   // that bit only: never the temperature bits
    }
}

void test_temperature_none_value() {
    // the "no sensor" value must be a number the unchanged PC decoder accepts, and it must not be a possible reading
    CHECK(BR_TEMP_NONE_C == -999.0 && BR_TEMP_NONE_C < -273.15);
    const std::string line = aether::encode_ascii_telemetry(4.95, 0.081, 0.0, BR_TEMP_NONE_C, 0);
    CHECK(line == "TLM:U_BUS=4.95,I_DC=0.081,RPM=0.0,TEMP_C=-999.0,STATUS=0\n");
    try {
        const aether::Telemetry t = aether::decode_ascii_telemetry(line);
        CHECK(t.temp_c == BR_TEMP_NONE_C && t.status == 0 && t.u_bus == 4.95);
    } catch (const std::exception&) {
        CHECK(!"the C++ decoder refused the no-sensor temperature");
    }
    char buf[BR_TLM_MAX];
    const size_t n = br_format_telemetry(buf, sizeof buf, 4.95, 0.081, 0.0, BR_TEMP_NONE_C, 0);
    CHECK(std::string(buf, n) == line);
}

struct SimDc {
    br_bridge b;
    uint32_t now = 0;
    br_adc_raw raw;
    double edge_rpm = 0.0;
    std::vector<std::string> replies;
    SimDc() {
        br_bridge_init_profile(&b, 0, 16.0, BR_PROFILE_DCMOTOR);
        // the checks that use SimDc were written for a terminal sample in every PWM off-time (BR_EMF_IN_PWM, which stays as an alternative):
        // they keep that method. The window method has its own tests (HalSim).
        b.cfg.emf_method = BR_EMF_IN_PWM;
        b.cfg.emf_duty_max = 0.70;
        raw = raw_counts(2048, 100, 1000);   // 4.95 V, 0.081 A, 2.42 V at the motor terminal
    }
    int feed(const std::string& bytes) {
        int n = 0;
        for (unsigned char c : bytes) n += br_bridge_feed(&b, c, now);
        return n;
    }
    void tick(int n = 1) {
        for (int i = 0; i < n; ++i) {
            now += 10;
            br_bridge_tick_dc(&b, now, &raw, edge_rpm);
            char buf[BR_TLM_MAX];
            for (size_t k; (k = br_bridge_reply(&b, buf, sizeof buf)) > 0;) replies.emplace_back(buf, k);
        }
    }
    void run(double duty, int ms) {
        for (int t = 0; t < ms; t += 100) { feed(aether::encode_ascii_command(duty, 5.0)); tick(10); }
    }
    void arm() { run(0.0, 100); run(0.0, static_cast<int>(b.cfg.arm_hold_ms) + 200); }
};

void test_dc_bridge() {
    // power-up: undriven, and the first answer has the hand-computed numbers and the no-sensor temperature
    {
        SimDc s;
        CHECK(s.b.sup.state == BR_DISARMED && s.b.dc.pwm_active == 0 && s.b.dc.dir1 == 0 && s.b.dc.dir2 == 0 && s.b.dc.en == 0 && s.b.pwm_compare == 0);
        s.feed("SET:DUTY=0.0000,U_BUS=5.00\n");
        s.tick();
        CHECK(s.replies.size() == 1);
        // 2048 counts: 2048 * 3.3 / 4095 = 1.6504 V, times 3 = 4.9512 V.  100 counts: 0.0806 V over 1 ohm = 0.081 A.  ke is not set: 0.0 rpm
        if (s.replies.size() == 1) CHECK(s.replies[0] == "TLM:U_BUS=4.95,I_DC=0.081,RPM=0.0,TEMP_C=-999.0,STATUS=0\n");
        CHECK(s.b.sup.state == BR_ARMING && s.b.dc.pwm_active == 0 && s.b.dc.en == 0);   // arming: still undriven
    }
    // armed and running: the driver is enabled and the PWM compare value is the duty times the period
    {
        SimDc s;
        s.arm();
        CHECK(s.b.sup.state == BR_RUNNING && s.b.dc.pwm_active == 1 && s.b.dc.en == 1 && s.b.pwm_compare == 0);
        s.run(0.2, 1000);
        CHECK(s.b.sup.out == 0.2 && s.b.pwm_compare == 160);                // 0.2 * 800
        s.run(1.0, 2000);
        CHECK(s.b.sup.out == s.b.cfg.duty_max && s.b.pwm_compare == 400);   // 0.5 * 800, held at the hard maximum
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).status == BR_ST_DUTY_LIMITED);
        // a trip: the output pins are undriven in the same tick, although the reported output ramps down
        s.raw = raw_counts(2048, 700, 1000);     // 700 counts: 0.564 A, above the 0.3 A limit
        s.feed(aether::encode_ascii_command(0.5, 5.0));
        s.tick();
        CHECK(s.b.sup.state == BR_TRIPPED && s.b.sup.out > 0.0);
        CHECK(s.b.dc.pwm_active == 0 && s.b.pwm_compare == 0 && s.b.dc.dir1 == 0 && s.b.dc.dir2 == 0 && s.b.dc.en == 0);
        CHECK((aether::decode_ascii_telemetry(s.replies.back()).status & BR_ST_OVERCURRENT) != 0);
        // a link timeout is undriven as well
        SimDc t;
        t.arm();
        t.run(0.3, 1000);
        CHECK(t.b.dc.pwm_active == 1);
        t.tick(60);
        CHECK(t.b.sup.state == BR_DISARMED && t.b.dc.pwm_active == 0 && t.b.pwm_compare == 0 && t.b.dc.en == 0);
    }
    // the ADC: a time out in any sample, or no sample at all, is a power sensor failure and trips
    {
        SimDc s;
        s.arm();
        s.run(0.2, 500);
        s.raw.faults = 1;
        s.tick(3);
        CHECK(s.b.sup.state == BR_TRIPPED && (s.b.sup.status & BR_ST_SENSOR_POWER) && s.b.dc.pwm_active == 0);
        SimDc u;
        u.arm();
        u.run(0.2, 500);
        u.raw = raw_counts(2048, 100, 1000, 0, 0);   // the sampling interrupt never ran
        u.tick(3);
        CHECK(u.b.sup.state == BR_TRIPPED && (u.b.sup.status & BR_ST_SENSOR_POWER));
        // one bad tick is not enough (sensor_fail_ticks = 3), but the throttle does not rise during it
        SimDc v;
        v.arm();
        v.run(0.3, 500);
        const double before = v.b.sup.out;
        v.raw.faults = 1;
        v.feed(aether::encode_ascii_command(0.5, 5.0));
        v.tick();
        CHECK(v.b.sup.state == BR_RUNNING && v.b.sup.out == before);
    }
    // duty between 0 and on_duty_min: the on-time is too short, the last bus voltage and current are held
    {
        SimDc s;
        s.arm();
        s.feed(aether::encode_ascii_command(0.1, 5.0));
        s.tick();                                          // the output is 0.005 now, bus 4.95 V and 0.081 A were measured at duty 0
        s.raw = raw_counts(100, 3000, 1000);               // junk that must not be used while the duty is between 0 and 0.15
        for (int i = 0; i < 30; ++i) {
            if (i % 10 == 0) s.feed(aether::encode_ascii_command(0.1, 5.0));
            s.tick();
            if (s.b.sup.out > 0.0 && s.b.sup.out < s.b.cfg.on_duty_min) CHECK(s.b.sup.state == BR_RUNNING);
        }
        CHECK(s.b.sup.out == 0.1 && s.b.sup.state == BR_RUNNING);
        CHECK(std::fabs(s.b.meas.u_bus_v - 4.9512) < 1e-3 && std::fabs(s.b.meas.i_dc_a - 0.0806) < 1e-3);   // held
        // from on_duty_min up the new values are taken: 3000 counts are 2.417 A and trip
        s.run(0.2, 500);
        CHECK(s.b.sup.state == BR_TRIPPED && (s.b.sup.status & BR_ST_OVERCURRENT));
    }
    // back-EMF: invalid above emf_duty_max (last value kept), valid again below it; and at duty 0 it is valid
    {
        SimDc s;
        s.b.cfg.duty_max = 0.95;
        s.b.cfg.rise_step = 0.05;
        s.b.cfg.fall_step = 0.05;
        s.arm();
        s.tick(3);
        CHECK(s.b.emf_valid == 1 && std::fabs(s.b.emf_v - 2.41758) < 1e-4);      // 1000 counts: 0.80586 V * 3
        s.raw = raw_counts(2048, 100, 2000);                                      // the motor speeds up: 4.835 V
        s.run(0.5, 400);
        CHECK(s.b.sup.out == 0.5 && s.b.emf_valid == 1 && std::fabs(s.b.emf_v - 4.83516) < 1e-4);
        s.run(0.9, 600);
        CHECK(s.b.sup.out == 0.9 && s.b.emf_valid == 0);                          // no usable off-time at duty 0.9
        const double held = s.b.emf_v;
        s.raw = raw_counts(2048, 100, 3000);                                      // 7.253 V at the terminal, but it must not be taken
        s.run(0.9, 300);
        CHECK(s.b.emf_valid == 0 && s.b.emf_v == held);                           // held at the last valid value
        s.run(0.4, 600);
        CHECK(s.b.sup.out == 0.4 && s.b.emf_valid == 1 && std::fabs(s.b.emf_v - 7.25275) < 1e-4);   // valid again, new value
        // no off-time sample at all: invalid, value kept
        s.raw = raw_counts(2048, 100, 500, 50, 0);
        s.tick();
        CHECK(s.b.emf_valid == 0 && std::fabs(s.b.emf_v - 7.25275) < 1e-4);
    }
    // while the output is above emf_duty_max, each tick's emf_valid is 0 (checked tick by tick)
    {
        SimDc s;
        s.b.cfg.duty_max = 0.95;
        s.b.cfg.rise_step = 0.05;
        s.arm();
        int invalid_above = 0;
        for (int i = 0; i < 100; ++i) {
            if (i % 10 == 0) s.feed(aether::encode_ascii_command(0.9, 5.0));
            const double duty_before = s.b.sup.out;
            s.tick();
            if (duty_before > s.b.cfg.emf_duty_max) { CHECK(s.b.emf_valid == 0); ++invalid_above; }
            else CHECK(s.b.emf_valid == 1);
        }
        CHECK(invalid_above > 20);
    }
    // speed: 0 while ke is not set, back-EMF estimate once it is, edges or none by configuration
    {
        SimDc s;
        s.raw = raw_counts(2048, 100, 1365);                 // 1365 counts: 1.1 V at the pin, 3.3 V at the motor terminal
        s.arm();
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).rpm == 0.0);   // ke unset: nothing invented
        s.b.cfg.ke_v_s_per_rad = 0.005;                      // 3.3 V / 0.005 = 660 rad/s = 6302.54 rpm
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        CHECK(s.replies.back() == "TLM:U_BUS=4.95,I_DC=0.081,RPM=6302.5,TEMP_C=-999.0,STATUS=0\n");
        s.b.cfg.speed_source = BR_SPEED_NONE;
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).rpm == 0.0);
        s.b.cfg.speed_source = BR_SPEED_EDGES;
        s.edge_rpm = 1234.5;
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).rpm == 1234.5);
    }
    // overspeed through the back-EMF estimate: ke 0.002, 2482 counts = 6.0 V at the terminal = 28648 rpm, above rpm_max
    {
        SimDc s;
        s.b.cfg.ke_v_s_per_rad = 0.002;
        s.arm();
        s.raw = raw_counts(2048, 100, 2482);
        s.feed("SET:DUTY=0.0000\n");
        s.tick();
        CHECK(s.b.sup.state == BR_TRIPPED && (s.b.sup.status & BR_ST_OVERSPEED));
    }
    // the telemetry current: measured motor current by default, duty times it when asked for the DC bus average
    {
        SimDc s;
        s.b.cfg.i_max_a = 1.0;
        s.raw = raw_counts(2048, 410, 1000);                 // 410 counts: 0.3304 A, above the default limit of 0.3 A
        s.arm();
        s.run(0.2, 600);
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).i_dc == 0.330);
        s.b.cfg.i_report_scaled = 1;
        s.feed(aether::encode_ascii_command(0.2, 5.0));
        s.tick();
        CHECK(std::fabs(aether::decode_ascii_telemetry(s.replies.back()).i_dc - 0.2 * 0.3304) < 0.0006);
    }
    // an ESC profile bridge still writes its real temperature
    {
        Sim s;
        s.arm();
        s.feed(aether::encode_ascii_command(0.0, 12.0));
        s.tick();
        CHECK(aether::decode_ascii_telemetry(s.replies.back()).temp_c == 25.0);
        CHECK(s.b.cfg.profile == BR_PROFILE_ESC);
    }
}

// the DC bridge path with random bytes, drivers, ADC values and faults: the safety invariants of the output pins
void test_dc_random() {
    std::mt19937_64 rng(777);
    auto u01 = [&] { return std::uniform_real_distribution<double>(0.0, 1.0)(rng); };
    long answers = 0, driving = 0, undriven_checks = 0, emf_invalid = 0;
    for (int q = 0; q < 100; ++q) {
        SimDc s;
        const int fam = q % 4;
        br_dc_driver_preset(&s.b.cfg, fam);
        br_dc_levels run_lv;
        br_dc_outputs(&s.b.cfg, 1, &run_lv);
        s.b.cfg.ke_v_s_per_rad = (q % 3 == 0) ? 0.0 : 0.004;
        const uint32_t period = br_pwm_period_ticks(&s.b.cfg);
        int fault_left = 0, fault_kind = 0, silence = 0;
        for (int t = 0; t < 3000; ++t) {
            std::string bytes;
            if (silence > 0) --silence;
            else {
                if (u01() < 0.004) silence = 1 + static_cast<int>(rng() % 90);
                if (u01() < 0.3) {
                    const double pick = u01();
                    const double d = pick < 0.3 ? 0.0 : pick < 0.6 ? u01() : u01() * s.b.cfg.duty_max;
                    bytes = aether::encode_ascii_command(d, 5.0);
                }
                if (u01() < 0.02) bytes += std::string(1 + rng() % 90, static_cast<char>(rng() & 0xFF)) + "\n";
            }
            s.feed(bytes);
            // nominal ADC sums with a little noise
            const uint32_t jitter = static_cast<uint32_t>(rng() % 20);
            s.raw = raw_counts(2040 + jitter, 90 + jitter, 800 + 5 * jitter, 40 + static_cast<uint32_t>(rng() % 20), 40 + static_cast<uint32_t>(rng() % 20));
            if (fault_left == 0 && u01() < 0.004) { fault_kind = static_cast<int>(rng() % 6); fault_left = 1 + static_cast<int>(rng() % 25); }
            if (fault_left > 0) {
                --fault_left;
                if (fault_kind == 0) s.raw = raw_counts(2048, 900, 1000);          // over-current
                else if (fault_kind == 1) s.raw.faults = 1;                         // ADC time out
                else if (fault_kind == 2) s.raw = raw_counts(2048, 100, 1000, 0, 0);  // no samples
                else if (fault_kind == 3) s.raw = raw_counts(3500, 100, 1000);     // 8.4 V: over-voltage
                else if (fault_kind == 4) s.raw = raw_counts(2048, 100, 4095, 50, 0);   // no off-time samples
                else s.raw = raw_counts(2048, 100, 4095);                           // very fast: 9.9 V terminal
            }
            const double out_before = s.b.sup.out;
            const size_t before = s.replies.size();
            const uint32_t pending_before = s.b.pending;
            s.tick();
            const br_bridge& b = s.b;
            // THE invariants of the pins: undriven unless RUNNING, and the rest levels are all 0
            if (b.sup.state != BR_RUNNING) {
                CHECK(b.dc.pwm_active == 0 && b.pwm_compare == 0 && b.dc.dir1 == 0 && b.dc.dir2 == 0 && b.dc.en == 0);
                ++undriven_checks;
            } else {
                CHECK(b.dc.pwm_active == 1 && b.dc.dir1 == run_lv.dir1 && b.dc.dir2 == run_lv.dir2 && b.dc.en == run_lv.en);
                CHECK(b.pwm_compare == br_duty_to_compare(b.sup.out, period));
                CHECK(b.pwm_compare <= br_duty_to_compare(b.cfg.duty_max, period));
                if (b.pwm_compare > 0) ++driving;
            }
            CHECK(b.sup.out >= 0.0 && b.sup.out <= b.cfg.duty_max);
            // the back-EMF flag follows the duty of the tick that just ended
            const bool want_valid = b.cfg.driver_coasts && s.raw.faults == 0 && s.raw.n_off > 0 && out_before <= b.cfg.emf_duty_max;
            CHECK((b.emf_valid != 0) == want_valid);
            if (!want_valid) ++emf_invalid;
            // the answers: one per command, all parse, no temperature is invented, status matches
            const size_t got = s.replies.size() - before;
            CHECK(got == pending_before && b.pending == 0);
            answers += static_cast<long>(got);
            for (size_t k = before; k < s.replies.size(); ++k) {
                try {
                    const aether::Telemetry tm = aether::decode_ascii_telemetry(s.replies[k]);
                    CHECK(tm.temp_c == BR_TEMP_NONE_C);
                    CHECK(tm.status == static_cast<int>(b.sup.status));
                    CHECK(tm.u_bus >= 0.0 && tm.rpm >= 0.0);
                    if (b.cfg.ke_v_s_per_rad == 0.0) CHECK(tm.rpm == 0.0);          // no speed without ke
                    CHECK((tm.status & (BR_ST_OVERTEMP | BR_ST_SENSOR_TEMP)) == 0);
                } catch (const std::exception&) {
                    CHECK(!"the library could not parse a line of the DC bridge");
                }
            }
            ++g_random_steps;
        }
    }
    std::printf("  DC profile path: %ld answers, %ld ticks driving, %ld ticks checked undriven, %ld ticks with the back-EMF held\n", answers, driving, undriven_checks, emf_invalid);
    CHECK(answers > 15000 && driving > 10000 && undriven_checks > 50000 && emf_invalid > 1000);
}

// ------------------------------------------------------------------------------ 4. randomized
struct Fault { int kind = -1; int left = 0; };

// a healthy measurement for a configuration, and a measurement that breaks exactly one limit of it
br_meas nominal(const br_config& c) {
    br_meas m{};
    m.u_bus_v = 0.5 * (c.v_min_v + c.v_max_v);
    m.i_dc_a = 0.1 * c.i_max_a;
    m.rpm = 0.3 * c.rpm_max;
    m.temp_c = 30.0;
    m.ina_ok = 1;
    m.temp_age_ms = 100;
    return m;
}

void apply_fault(br_meas& m, int kind, const br_config& c) {
    switch (kind) {
        case 0: m.i_dc_a = 2.0 * c.i_max_a; break;
        case 1: m.i_dc_a = -2.0 * c.i_max_a; break;
        case 2: m.u_bus_v = c.v_max_v + 1.0; break;
        case 3: m.u_bus_v = 0.5 * c.v_min_v; break;
        case 4: m.temp_c = c.temp_max_c + 15.0; break;
        case 5: m.ina_ok = 0; break;
        case 6: m.temp_age_ms = 9000; break;
        case 7: m.rpm = 1.5 * c.rpm_max; break;
        case 8: m.i_dc_a = std::nan(""); break;
        default: break;
    }
}

struct RandStats { long trips = 0, rearms = 0, running_ticks = 0, spinning_ticks = 0, link_loss = 0, sequences = 0, limited_ticks = 0, unlimited_running = 0; };

void random_run(const br_config& cfg, uint64_t seed, int sequences, int ticks, RandStats& st) {
    std::mt19937_64 rng(seed);
    auto u01 = [&] { return std::uniform_real_distribution<double>(0.0, 1.0)(rng); };
    const int ramp_ticks = static_cast<int>(std::ceil(cfg.duty_max / cfg.fall_step_trip)) + 1;
    for (int q = 0; q < sequences; ++q) {
        br_config c = cfg;
        br_sup s;
        br_sup_init(&s, 0);
        br_cmd cmd{};
        br_meas m = nominal(c);
        uint32_t now = static_cast<uint32_t>(rng());   // any start, wraps included
        Fault f;
        int silence = 0;
        bool armed_ever = false;
        int tripped_ticks = 0;
        uint32_t arm_started = 0;
        for (int t = 0; t < ticks; ++t) {
            now += 10;
            m = nominal(c);
            // command traffic
            bool sent = false;
            double sent_duty = -1.0;
            if (silence > 0) { --silence; }
            else {
                if (u01() < 0.004) silence = 1 + static_cast<int>(rng() % 90);
                if (u01() < 0.3) {
                    const double pick = u01();
                    double d = pick < 0.3 ? 0.0 : pick < 0.7 ? u01() : u01() * c.duty_max;
                    cmd.seq++;
                    cmd.t_ms = now;
                    cmd.duty = d;
                    cmd.u_bus_v = 24.0;
                    sent = true;
                    sent_duty = d;
                }
            }
            // faults
            if (f.left == 0 && u01() < 0.004) { f.kind = static_cast<int>(rng() % 9); f.left = 1 + static_cast<int>(rng() % 25); }
            const bool fault_now = f.left > 0;
            if (fault_now) { apply_fault(m, f.kind, c); --f.left; }

            const br_state prev_state = s.state;
            const double prev_out = s.out;
            br_sup_step(&s, &c, now, &cmd, &m);
            ++g_random_steps;

            const double eps = 1e-12;
            CHECK(!std::isnan(s.out));
            CHECK(s.out >= 0.0 && s.out <= c.duty_max);                       // within 0 and the hard maximum
            CHECK(s.out <= prev_out + c.rise_step + eps);                       // never rises faster than the limit
            if (s.out > prev_out) CHECK(s.state == BR_RUNNING);                 // only RUNNING can raise it
            if (s.state == BR_ARMING) CHECK(s.out == 0.0);                      // output is 0 while arming
            if (s.state == BR_DISARMED || s.state == BR_TRIPPED) CHECK(s.out <= prev_out);   // and never rises when not running
            if (s.state == BR_ARMING) armed_ever = true;
            if (s.out > 0.0) CHECK(armed_ever);                                 // nothing moves before an arming
            // running normally means status 0, except bit 1024: set exactly while RUNNING and the last valid command exceeds duty_max
            const bool over = cmd.seq != 0 && cmd.duty > c.duty_max;
            CHECK(((s.status & BR_ST_DUTY_LIMITED) != 0) == (s.state == BR_RUNNING && over));
            if (s.state == BR_RUNNING) CHECK(s.status == (over ? BR_ST_DUTY_LIMITED : 0u));
            if (s.state == BR_RUNNING && over) { ++st.limited_ticks; CHECK(s.out <= c.duty_max); }
            if (s.state == BR_RUNNING && !over) ++st.unlimited_running;
            if (s.state == BR_TRIPPED) CHECK((s.status & BR_ST_TRIP_MASK) != 0);
            // a command that is not fresh cannot keep the bridge running or arming
            const bool stale = cmd.seq == 0 || static_cast<uint32_t>(now - cmd.t_ms) > c.cmd_timeout_ms;
            if (stale) CHECK(s.state == BR_DISARMED || s.state == BR_TRIPPED);
            // arming only from a new duty-0 command with the output already at 0
            if (s.state == BR_ARMING && prev_state != BR_ARMING) {
                CHECK(prev_state == BR_DISARMED || prev_state == BR_TRIPPED);
                CHECK(sent && sent_duty == 0.0 && prev_out == 0.0);
                arm_started = now;
                if (prev_state == BR_TRIPPED) ++st.rearms;
            }
            if (s.state == BR_RUNNING && prev_state != BR_RUNNING) {
                CHECK(prev_state == BR_ARMING);
                CHECK(static_cast<uint32_t>(now - arm_started) >= c.arm_hold_ms);
            }
            // a trip leaves only through an arming
            if (prev_state == BR_TRIPPED && s.state != BR_TRIPPED) CHECK(s.state == BR_ARMING);
            // after a trip: at least the trip ramp every tick, 0 within the ramp time, and it stays 0
            if (s.state == BR_TRIPPED) {
                if (prev_state != BR_TRIPPED) { tripped_ticks = 0; ++st.trips; }
                ++tripped_ticks;
                CHECK(s.out <= std::fmax(prev_out - c.fall_step_trip, 0.0) + eps);
                if (tripped_ticks >= ramp_ticks) CHECK(s.out == 0.0);
            }
            // the causes that are checked directly every tick must trip in the tick they appear
            if (fault_now && (f.kind == 0 || f.kind == 1 || f.kind == 2 || f.kind == 7 || f.kind == 8)) CHECK(s.state == BR_TRIPPED);
            if (fault_now && (f.kind == 4 || f.kind == 6) && c.temp_sensor_present) CHECK(s.state == BR_TRIPPED);
            // without a temperature sensor the two temperature causes and their bits do not exist
            if (!c.temp_sensor_present) CHECK((s.status & (BR_ST_OVERTEMP | BR_ST_SENSOR_TEMP)) == 0);
            if (fault_now && f.kind == 3 && prev_out > 0.0) CHECK(s.state == BR_TRIPPED);
            if (s.state == BR_RUNNING) ++st.running_ticks;
            if (s.out > 0.0) ++st.spinning_ticks;
            if (prev_state == BR_RUNNING && s.state == BR_DISARMED) ++st.link_loss;
        }
        ++st.sequences;
    }
}

void test_random() {
    RandStats st;
    br_config a;
    br_config_default(&a);
    random_run(a, 1, 300, 2000, st);
    br_config b = a;
    b.duty_max = 0.8;
    b.rise_step = 0.05;
    b.fall_step = 0.02;
    b.fall_step_trip = 0.2;
    b.cmd_timeout_ms = 200;
    b.arm_hold_ms = 300;
    b.sensor_fail_ticks = 1;
    random_run(b, 2, 300, 2000, st);
    // the DC motor profile: its own limits, no temperature sensor; and the ESC limits with the temperature sensor switched off
    br_config d;
    br_config_default_dcmotor(&d);
    random_run(d, 3, 300, 2000, st);
    br_config d2 = d;
    d2.duty_max = 0.9;
    d2.rise_step = 0.05;
    d2.fall_step = 0.05;
    d2.fall_step_trip = 0.3;
    d2.cmd_timeout_ms = 200;
    d2.arm_hold_ms = 100;
    d2.sensor_fail_ticks = 2;
    random_run(d2, 4, 300, 2000, st);
    br_config a2 = a;
    a2.temp_sensor_present = 0;
    random_run(a2, 5, 100, 2000, st);
    std::printf("  random: %ld sequences, %ld steps, %ld trips, %ld re-armings from a trip, %ld ticks running, %ld ticks with output > 0, %ld link losses, %ld running ticks with bit 1024\n",
                st.sequences, g_random_steps, st.trips, st.rearms, st.running_ticks, st.spinning_ticks, st.link_loss, st.limited_ticks);
    // the invariants must not be vacuous
    CHECK(st.trips > 1000);
    CHECK(st.rearms > 200);
    CHECK(st.spinning_ticks > 100000);
    CHECK(st.link_loss > 100);
    CHECK(st.limited_ticks > 10000 && st.unlimited_running > 10000);   // both sides of the 1024 bit are exercised
}

// ------------------------------------------------------------------------------ 3e. back-EMF measurement window (DC profile)
// The sampling plan of the hardware interrupt, run on the PC: br_sampler_event is the code the interrupt calls.
void test_sampler() {
    br_config c;
    br_config_default_dcmotor(&c);
    br_sampler s;
    br_sampler_init(&s);
    int started = 0;
    // no request: no window, one on-time sample in on_sample_div periods, nothing else
    long on = 0, off = 0, win = 0;
    for (int i = 0; i < 1000; ++i) {
        const br_plan p = br_sampler_event(&s, &c, 0, &started);
        on += p.sample_on;
        off += p.output_off;
        win += p.sample_win;
        CHECK(!started);
    }
    CHECK(on == 250 && off == 0 && win == 0);
    // a request starts exactly one window of emf_window_ms * pwm_hz / 1000 = 40 events: output off in events 0 .. 39, first terminal sample
    // in event 20 (half), second in event 40 (the end, where the commanded compare is written again), no current sample in events 0 .. 40
    const int W = static_cast<int>(c.emf_window_ms * c.pwm_hz / 1000.0 + 0.5);
    CHECK(W == 40);
    long starts = 0, outs = 0, s1 = 0, s2 = 0, on_in_window = 0, on_after = 0;
    int first_s1 = -1, first_s2 = -1, first_on_after = -1;
    for (int ev = 0; ev <= W + 10; ++ev) {
        const int req = ev == 0 || ev == 5;   // the second request arrives while the window runs and must not start another
        const br_plan p = br_sampler_event(&s, &c, req, &started);
        starts += started;
        outs += p.output_off;
        if (p.sample_win == 1) { ++s1; first_s1 = ev; }
        if (p.sample_win == 2) { ++s2; first_s2 = ev; }
        if (ev <= W) on_in_window += p.sample_on;
        else if (p.sample_on) { ++on_after; if (first_on_after < 0) first_on_after = ev; }
    }
    CHECK(starts == 1 && outs == W && s1 == 1 && s2 == 1 && first_s1 == W / 2 && first_s2 == W);
    CHECK(on_in_window == 0);                                  // the window is left out of the current and bus voltage samples
    CHECK(on_after >= 2 && first_on_after == W + static_cast<int>(c.on_sample_div));   // and they resume after the window, on the usual decimation
    CHECK(!s.active);
    // the alternative method has no window, and a driver that brakes has none either
    br_config alt = c;
    alt.emf_method = BR_EMF_IN_PWM;
    br_sampler_init(&s);
    long cc1 = 0;
    for (int i = 0; i < 100; ++i) {
        const br_plan p = br_sampler_event(&s, &alt, 1, &started);
        CHECK(!started && !p.output_off && !p.sample_win);
        if (p.sample_on) cc1 += br_sampler_cc1(&s);
        CHECK(br_sampler_cc1(&s) == 0);                        // one terminal sample per sampled period at most
    }
    CHECK(cc1 == 25);
    br_config brake = c;
    brake.driver_coasts = 0;
    br_sampler_init(&s);
    for (int i = 0; i < 100; ++i) {
        const br_plan p = br_sampler_event(&s, &brake, 1, &started);
        CHECK(!started && !p.output_off && !p.sample_win);
    }
    // a different window length
    br_config c4 = c;
    c4.emf_window_ms = 5;
    br_sampler_init(&s);
    long outs4 = 0;
    for (int i = 0; i < 200; ++i) outs4 += br_sampler_event(&s, &c4, i == 0, &started).output_off;
    CHECK(outs4 == 100);
}

// A discrete RL motor with a back-EMF, in the TEST only. A constant speed (a stand-in for a heavy rotor over 2 ms), so that the voltage of the
// terminal OUT1 relative to ground over the PWM and over the window can be computed with 1 us steps:
//   driven:            the bridge puts U_supply across the motor
//   off, current > 0:  fast decay through the bridge diodes, OUT1 sits one diode drop below ground, the motor sees -(U_supply + 2 U_d)
//   off, current = 0:  the terminal shows the back-EMF E, minus the drop of the diode that clamps the other terminal
//   L di/dt = u - E - R i                 (i never below 0: the diodes block)
struct RlMotor {
    double R = 5.0, L = 0.2e-3, ke = 0.005, omega = 200.0, vs = 5.0, vd = 0.5, i = 0.0;
    double step(bool on) {   // one microsecond; returns the voltage at OUT1
        const double dt = 1e-6, e = ke * omega;
        if (on) {
            i += (vs - e - R * i) / L * dt;
            if (i < 0.0) i = 0.0;
            return vs;
        }
        if (i > 0.0) {
            const double inew = i + (-(vs + 2.0 * vd) - e - R * i) / L * dt;
            i = inew > 0.0 ? inew : 0.0;
            return -vd;
        }
        return e - vd;
    }
};

// The hardware as far as the core can see it: the PWM timer, the sampling interrupt (br_sampler_event), the ADC, and the motor.
struct HalSim {
    br_bridge b;
    RlMotor m;
    br_sampler smp;
    br_adc_raw acc{};
    uint32_t now = 0, preload = 0, shadow = 0, target = 0, first_sum = 0;
    bool win_pending = false;
    long windows_started = 0, windows_done = 0, windows_while_not_running = 0, on_in_window = 0, pulses_in_window = 0, driven_in_window = 0;
    long windows_requested_not_running = 0, ticks = 0;
    std::vector<std::string> replies;
    std::vector<double> i_ticks, rpm_ticks;
    std::vector<int> win_tick;
    explicit HalSim(const RlMotor& motor) : m(motor) {
        br_bridge_init_profile(&b, 0, 16.0, BR_PROFILE_DCMOTOR);
        b.cfg.ke_v_s_per_rad = 0.005;
        b.cfg.emf_offset_v = 0.5;        // the diode drop of the model: with it the estimate is exact
        b.cfg.i_max_a = 2.0;
        b.cfg.duty_max = 0.95;           // a drive at 0.9: with fast decay a current only builds up above about (U + 2 Ud + E) / (2 U + 2 Ud) = 0.64
        b.cfg.emf_duty_max = 0.95;
        b.cfg.rise_step = 0.05;
        br_sampler_init(&smp);
    }
    static uint32_t counts(double adc_volts, const br_config& c) {
        const double v = std::round(adc_volts / c.vref_v * BR_ADC_FULL_SCALE);
        return static_cast<uint32_t>(v < 0.0 ? 0.0 : (v > BR_ADC_FULL_SCALE ? BR_ADC_FULL_SCALE : v));
    }
    void period() {
        const br_config& c = b.cfg;
        const bool was_active = smp.active != 0;
        const uint32_t ev_before = smp.ev;
        int started = 0;
        const br_plan p = br_sampler_event(&smp, &c, win_pending, &started);
        if (started) {
            win_pending = false;
            ++windows_started;
            if (b.sup.state != BR_RUNNING) ++windows_while_not_running;
        }
        shadow = preload;                                  // the preloaded compare value is loaded at the update event
        preload = p.output_off ? 0u : target;
        const bool in_win = was_active || started;
        const uint32_t period_ticks = br_pwm_period_ticks(&c);
        const int steps = static_cast<int>(period_ticks / 16u);   // us per period
        const int on_us = b.dc.pwm_active ? static_cast<int>(shadow / 16u) : 0;
        if (in_win && ev_before >= 1 && ev_before <= smp.win_total && shadow != 0) ++pulses_in_window;   // the periods 1 .. W must have no pulse
        std::vector<double> term(static_cast<size_t>(steps)), cur(static_cast<size_t>(steps));
        for (int k = 0; k < steps; ++k) {
            term[static_cast<size_t>(k)] = m.step(k < on_us);
            cur[static_cast<size_t>(k)] = m.i;
            if (in_win && ev_before >= 1 && ev_before <= smp.win_total && k < on_us) ++driven_in_window;
        }
        if (p.sample_on) {
            if (in_win) ++on_in_window;
            acc.n_on++;
            acc.sum_cur += counts(cur[1] * c.shunt_ohm + c.i_offset_v, c);
            acc.sum_bus += counts(m.vs / c.bus_divider + c.bus_offset_v, c);
        }
        if (p.sample_win) {
            uint32_t sum = 0;
            for (int k = 0; k < 4; ++k) sum += counts(term[static_cast<size_t>(1 + 5 * k)] / c.emf_divider, c);   // 4 conversions at +1, +6, +11, +16 us
            if (p.sample_win == 1) {
                first_sum = sum;
            } else {
                acc.win_sum1 = first_sum;
                acc.win_sum2 = sum;
                acc.win_n = 4;
                acc.win_done = 1;
            }
        }
    }
    void send(const std::string& bytes) {
        for (unsigned char ch : bytes) br_bridge_feed(&b, ch, now);
    }
    void tick() {
        const uint32_t periods = static_cast<uint32_t>(b.cfg.pwm_hz / 100.0);   // 10 ms
        for (uint32_t k = 0; k < periods; ++k) period();
        now += 10;
        ++ticks;
        const bool done = acc.win_done != 0;
        if (done) { ++windows_done; win_tick.push_back(static_cast<int>(ticks)); }
        br_bridge_tick_dc(&b, now, &acc, 0.0);
        acc = br_adc_raw{};
        if (b.win_request && b.sup.state != BR_RUNNING) ++windows_requested_not_running;
        target = b.dc.pwm_active ? b.pwm_compare : 0u;
        if (b.win_request) win_pending = true;
        if (!b.dc.pwm_active) win_pending = false;
        i_ticks.push_back(b.meas.i_dc_a);
        rpm_ticks.push_back(b.meas.rpm);
        char buf[BR_TLM_MAX];
        for (size_t n; (n = br_bridge_reply(&b, buf, sizeof buf)) > 0;) replies.emplace_back(buf, n);
    }
    // one command per 100 ms for ms milliseconds
    void run(double duty, int ms) {
        for (int t = 0; t < ms; t += 100) { send(aether::encode_ascii_command(duty, 5.0)); for (int k = 0; k < 10; ++k) tick(); }
    }
    void arm() { run(0.0, 100); run(0.0, static_cast<int>(b.cfg.arm_hold_ms) + 200); }
};

const double kRpmAt200 = 200.0 * 60.0 / 6.283185307179586;   // 1909.86 rpm at 200 rad/s: E = 1.0 V at k_e = 0.005

void test_window_physics() {
    // the decay time of the current after the drive is switched off: t = (L / R) ln((U + 2 Ud + E + R I) / (U + 2 Ud + E)), from L di/dt = -(U + 2 Ud + E + R i)
    // I = 0.58 A (the model at duty 0.9), U = 5 V, Ud = 0.5 V, E = 1.0 V, R = 5 ohm: 0.2 mH decays in 14 us, 10 mH in 0.69 ms, 200 mH in 13.9 ms
    auto decay_us = [](double L) { return 1e6 * (L / 5.0) * std::log((5.0 + 1.0 + 1.0 + 5.0 * 0.58) / (5.0 + 1.0 + 1.0)); };
    CHECK(std::fabs(decay_us(10e-3) - 693.0) < 3.0);
    CHECK(std::fabs(decay_us(0.2e-3) - 13.9) < 0.3);
    CHECK(std::fabs(decay_us(200e-3) - 13860.0) < 60.0);

    // (1) a short inductance (0.2 mH, decay 14 us): both samples of every window agree, and the estimate equals E / k_e within the tolerance
    {
        HalSim h{RlMotor{}};
        h.arm();
        h.run(0.9, 2500);
        CHECK(h.b.sup.state == BR_RUNNING && h.b.sup.status == 0);
        CHECK(h.windows_done >= 20 && h.windows_started == h.windows_done);
        int good = 0, checked = 0;
        for (size_t t = h.rpm_ticks.size() - 100; t < h.rpm_ticks.size(); ++t) {   // the last second
            ++checked;
            if (std::fabs(h.rpm_ticks[t] - kRpmAt200) <= 0.01 * kRpmAt200) ++good;
        }
        CHECK(good == checked);
        CHECK(std::fabs(h.b.emf_v - 1.0) < 0.02 && h.b.emf_valid == 1);
        CHECK(std::fabs(aether::decode_ascii_telemetry(h.replies.back()).rpm - kRpmAt200) <= 0.01 * kRpmAt200 + 0.05);
        // (4) the window is left out of the current average: the on-time current of a tick with a window equals that of its neighbours
        CHECK(h.on_in_window == 0);
        double ref = 0.0;
        for (size_t t = h.i_ticks.size() - 100; t < h.i_ticks.size(); ++t) ref += h.i_ticks[t] / 100.0;
        CHECK(ref > 0.0);   // not an absolute value: 2 us after the rising edge the current of this short inductance is still rising (see BRIDGE.md)
        int window_ticks_in_range = 0, in_range = 0;
        for (int wt : h.win_tick) {
            if (wt < static_cast<int>(h.i_ticks.size()) - 100) continue;
            ++window_ticks_in_range;
            if (std::fabs(h.i_ticks[static_cast<size_t>(wt - 1)] - ref) < 0.03 * ref) ++in_range;
        }
        CHECK(window_ticks_in_range >= 8 && in_range == window_ticks_in_range);
        // (3) while the window runs the output is undriven: no pulse in the periods of any window
        CHECK(h.pulses_in_window == 0 && h.driven_in_window == 0);
    }
    // (2) a long inductance (10 mH, decay 0.69 ms) with a short window (1 ms): the first sample (at 0.5 ms) still sees the clamp, the second does not,
    //     the samples disagree, the estimate is invalid and the reported speed is exactly 0 in every tick
    {
        RlMotor lm;
        lm.L = 10e-3;
        HalSim h{lm};
        h.b.cfg.emf_window_ms = 1;
        h.arm();
        h.run(0.9, 2500);
        CHECK(h.b.sup.state == BR_RUNNING && h.windows_done >= 20);
        bool all_zero = true;
        for (size_t t = h.rpm_ticks.size() - 150; t < h.rpm_ticks.size(); ++t) all_zero = all_zero && h.rpm_ticks[t] == 0.0;
        CHECK(all_zero && h.b.emf_valid == 0);
        CHECK(aether::decode_ascii_telemetry(h.replies.back()).rpm == 0.0);
    }
    // the same motor with the default window of 2 ms: both samples are after the decay, the estimate is valid
    {
        RlMotor lm;
        lm.L = 10e-3;
        HalSim h{lm};
        h.arm();
        h.run(0.9, 2500);
        CHECK(h.b.emf_valid == 1 && std::fabs(h.b.emf_v - 1.0) < 0.02);
        CHECK(std::fabs(h.rpm_ticks.back() - kRpmAt200) <= 0.01 * kRpmAt200);
    }
    // an inductance so long that even 2 ms are not enough (200 mH, decay 13.9 ms): both samples sit at the clamp, no information: invalid, RPM 0
    {
        RlMotor lm;
        lm.L = 200e-3;
        HalSim h{lm};
        h.arm();
        h.run(0.9, 3000);
        CHECK(h.windows_done >= 20 && h.b.emf_valid == 0 && h.rpm_ticks.back() == 0.0);
    }
    // the motor turns the other way: the terminal sits below ground, the clamp reads 0, invalid, RPM 0
    {
        RlMotor lm;
        lm.omega = -200.0;
        HalSim h{lm};
        h.arm();
        h.run(0.9, 2000);
        CHECK(h.windows_done >= 10 && h.b.emf_valid == 0 && h.rpm_ticks.back() == 0.0);
    }
    // no coast state (the L9110 data sheet): no window is ever requested and RPM is 0
    {
        HalSim h{RlMotor{}};
        br_dc_driver_preset(&h.b.cfg, BR_DRV_L9110);
        h.arm();
        h.run(0.5, 2000);
        CHECK(h.windows_started == 0 && h.rpm_ticks.back() == 0.0 && h.b.sup.state == BR_RUNNING);
    }
    // k_e not set: no window (it would cost 2 % of the duty for nothing) and RPM 0
    {
        HalSim h{RlMotor{}};
        h.b.cfg.ke_v_s_per_rad = 0.0;
        h.arm();
        h.run(0.5, 1500);
        CHECK(h.windows_started == 0 && h.rpm_ticks.back() == 0.0);
    }
    // a duty above emf_duty_max: no window, the estimate lapses after emf_hold_ms and RPM is 0; below it the windows come back
    {
        HalSim h{RlMotor{}};
        h.b.cfg.emf_duty_max = 0.6;
        h.arm();
        h.run(0.5, 1500);
        CHECK(h.b.emf_valid == 1);
        const long before = h.windows_started;
        h.run(0.9, 1500);
        CHECK(h.b.sup.out == 0.9 && h.windows_started - before <= 2);       // at most the windows of the ramp through 0.6 on the way up
        CHECK(h.b.emf_valid == 0 && h.rpm_ticks.back() == 0.0);
        h.run(0.4, 1500);
        CHECK(h.b.emf_valid == 1 && std::fabs(h.rpm_ticks.back() - kRpmAt200) <= 0.01 * kRpmAt200);
    }
    // (3) the window never runs while the bridge is not RUNNING, and the motor is undriven then: link time out, trip, disarmed
    {
        HalSim h{RlMotor{}};
        h.arm();
        h.run(0.5, 1500);
        CHECK(h.b.emf_valid == 1);
        int guard = 0;
        while (h.b.sup.state == BR_RUNNING && guard++ < 200) h.tick();   // no command: after 500 ms the bridge disarms, the motor is undriven in that tick
        const long started_running = h.windows_started;
        CHECK(h.b.sup.state == BR_DISARMED && h.b.dc.pwm_active == 0 && h.target == 0 && h.b.win_request == 0);
        for (int k = 0; k < 100; ++k) h.tick();
        CHECK(h.b.emf_valid == 0 && h.rpm_ticks.back() == 0.0);
        CHECK(h.windows_started == started_running);                         // not one more while disarmed
        CHECK(h.windows_requested_not_running == 0);
    }
    {
        HalSim h{RlMotor{}};
        h.arm();
        h.run(0.5, 1500);
        // a trip while a window may be running: raise the load current beyond the limit
        h.b.cfg.i_max_a = 0.001;
        h.run(0.5, 300);
        CHECK(h.b.sup.state == BR_TRIPPED);
        const long started = h.windows_started;
        for (int k = 0; k < 100; ++k) h.tick();
        CHECK(h.windows_started == started && h.windows_while_not_running == 0 && h.windows_requested_not_running == 0);
        CHECK(h.rpm_ticks.back() == 0.0 && h.b.dc.pwm_active == 0);
    }
}

// The same core against random raw values from the window method: the invariants of the new fields. No physics, the numbers are noise.
void test_dc_random_window() {
    std::mt19937_64 rng(31337);
    auto u01 = [&] { return std::uniform_real_distribution<double>(0.0, 1.0)(rng); };
    long requests = 0, valid_ticks = 0, zero_ticks = 0;
    for (int q = 0; q < 100; ++q) {
        br_bridge b;
        br_bridge_init_profile(&b, 0, 16.0, BR_PROFILE_DCMOTOR);
        br_dc_driver_preset(&b.cfg, q % 4);
        b.cfg.ke_v_s_per_rad = (q % 3 == 0) ? 0.0 : 0.004;
        uint32_t now = static_cast<uint32_t>(rng());
        int silence = 0;
        for (int t = 0; t < 3000; ++t) {
            now += 10;
            if (silence > 0) --silence;
            else {
                if (u01() < 0.004) silence = 1 + static_cast<int>(rng() % 90);
                if (u01() < 0.3) {
                    const double pick = u01();
                    const std::string cmd = aether::encode_ascii_command(pick < 0.3 ? 0.0 : (pick < 0.6 ? u01() : u01() * b.cfg.duty_max), 5.0);
                    for (unsigned char ch : cmd) br_bridge_feed(&b, ch, now);
                }
            }
            br_adc_raw raw = raw_counts(2040 + static_cast<uint32_t>(rng() % 20), 60 + static_cast<uint32_t>(rng() % 20), 0, 40 + static_cast<uint32_t>(rng() % 20), 0);
            if (u01() < 0.15) {                                  // a window ended: two samples, mostly agreeing, sometimes not, sometimes at the clamp
                raw.win_done = 1;
                raw.win_n = 4;
                const uint32_t base = static_cast<uint32_t>(rng() % 3000);
                const double kind = u01();
                raw.win_sum1 = 4 * base;
                raw.win_sum2 = kind < 0.6 ? 4 * (base + static_cast<uint32_t>(rng() % 6)) : (kind < 0.8 ? 4 * (base + 400) : 0u);
            }
            if (u01() < 0.01) raw.faults = 1;
            const br_state before = b.sup.state;
            const double valid_before = b.emf_valid;
            (void)valid_before;
            br_bridge_tick_dc(&b, now, &raw, 0.0);
            // a window is requested only while RUNNING, only for a driver that coasts, only with k_e set, and the pins are undriven otherwise
            if (b.win_request) {
                ++requests;
                CHECK(b.sup.state == BR_RUNNING && b.cfg.driver_coasts && b.cfg.ke_v_s_per_rad > 0.0 && b.sup.out <= b.cfg.emf_duty_max);
            }
            if (b.sup.state != BR_RUNNING) CHECK(b.dc.pwm_active == 0 && b.pwm_compare == 0 && b.dc.dir1 == 0 && b.dc.dir2 == 0 && b.dc.en == 0 && b.win_request == 0);
            // a valid estimate needs a RUNNING bridge before the tick, a coasting driver and k_e; otherwise the speed of this tick was exactly 0
            if (before != BR_RUNNING || !b.cfg.driver_coasts || b.cfg.ke_v_s_per_rad == 0.0) CHECK(b.meas.rpm == 0.0);
            if (b.emf_valid) { ++valid_ticks; CHECK(before == BR_RUNNING && b.cfg.driver_coasts); }
            if (b.meas.rpm == 0.0) ++zero_ticks;
            // never a stale value: invalid means RPM 0 in this tick
            if (!b.emf_valid) CHECK(b.meas.rpm == 0.0);
            CHECK(b.meas.rpm >= 0.0 && !std::isnan(b.meas.rpm));
            ++g_random_steps;
        }
    }
    std::printf("  DC window path: %ld windows requested, %ld ticks with a valid estimate, %ld ticks with RPM 0\n", requests, valid_ticks, zero_ticks);
    CHECK(requests > 500 && valid_ticks > 5000 && zero_ticks > 50000);
}

// What the core accepts as the result of a window: two samples that agree within the tolerance, after a request, while RUNNING.
void test_window_acceptance() {
    auto rig = []() {
        auto s = std::make_unique<SimDc>();
        s->b.cfg.emf_method = BR_EMF_WINDOW;
        s->b.cfg.emf_duty_max = 0.9;
        s->b.cfg.ke_v_s_per_rad = 0.005;
        s->arm();
        return s;
    };
    auto until_request = [](SimDc& s) {
        for (int k = 0; k < 40 && !s.b.win_request; ++k) { if (k % 10 == 0) s.feed(aether::encode_ascii_command(0.0, 5.0)); s.tick(); }
        return s.b.win_request != 0;
    };
    // agreeing samples (800 and 806 counts: 6 counts = 0.014 V x 3 = 0.04 V, inside 0.15 V): valid, the mean is used
    {
        auto s = rig();
        CHECK(until_request(*s));
        s->raw.win_done = 1; s->raw.win_n = 4; s->raw.win_sum1 = 4 * 800; s->raw.win_sum2 = 4 * 806;
        s->feed(aether::encode_ascii_command(0.0, 5.0));
        s->tick();
        // 803 counts: 803 * 3.3 / 4095 * 3 = 1.9413 V
        CHECK(s->b.emf_valid == 1 && std::fabs(s->b.emf_v - 1.9413) < 1e-3);
        CHECK(std::fabs(s->b.meas.rpm - 1.9413 / 0.005 * 60.0 / 6.283185307) < 0.1);
    }
    // disagreeing samples (800 and 900 counts: 0.73 V apart), both above the clamp: invalid, RPM exactly 0
    {
        auto s = rig();
        CHECK(until_request(*s));
        s->raw.win_done = 1; s->raw.win_n = 4; s->raw.win_sum1 = 4 * 800; s->raw.win_sum2 = 4 * 900;
        s->feed(aether::encode_ascii_command(0.0, 5.0));
        s->tick();
        CHECK(s->b.emf_valid == 0 && s->b.meas.rpm == 0.0);
    }
    // a result that nobody asked for (no request pending): ignored
    {
        auto s = rig();
        CHECK(until_request(*s));
        s->raw.win_done = 1; s->raw.win_n = 4; s->raw.win_sum1 = 4 * 800; s->raw.win_sum2 = 4 * 800;
        s->feed(aether::encode_ascii_command(0.0, 5.0));
        s->tick();                                  // accepted: it was asked for
        CHECK(s->b.emf_valid == 1);
        s->tick();                                  // the same result again, nothing was requested in between
        s->raw.win_done = 1;
        s->feed(aether::encode_ascii_command(0.0, 5.0));
        s->tick();
        CHECK(s->b.win_expected == 0 && s->b.emf_valid == 0 && s->b.meas.rpm == 0.0);
    }
    // an estimate lapses after emf_hold_ms without a new window: RPM 0
    {
        auto s = rig();
        CHECK(until_request(*s));
        s->raw.win_done = 1; s->raw.win_n = 4; s->raw.win_sum1 = 4 * 800; s->raw.win_sum2 = 4 * 800;
        s->feed(aether::encode_ascii_command(0.0, 5.0));
        s->tick();
        s->raw.win_done = 0;
        CHECK(s->b.emf_valid == 1 && s->b.meas.rpm > 0.0);
        for (int k = 0; k < 24; ++k) { if (k % 10 == 0) s->feed(aether::encode_ascii_command(0.0, 5.0)); s->tick(); }   // 240 ms: inside the hold of 250 ms
        CHECK(s->b.emf_valid == 1 && s->b.meas.rpm > 0.0);
        for (int k = 0; k < 3; ++k) { if (k == 0) s->feed(aether::encode_ascii_command(0.0, 5.0)); s->tick(); }
        // the window of these ticks would have been requested at 100 ms: nobody answers it, so it lapses
        CHECK(s->b.emf_valid == 0 && s->b.meas.rpm == 0.0);
    }
}

// ------------------------------------------------------------------------------ 5. conversions
void test_conversions() {
    CHECK(br_duty_to_ticks(0.5, 1000, 2000, 1) == 1500);
    CHECK(br_duty_to_ticks(0.0, 1000, 2000, 1) == 1000);
    CHECK(br_duty_to_ticks(1.0, 1000, 2000, 1) == 2000);
    CHECK(br_duty_to_ticks(0.5, 1000, 2000, 16) == 24000);   // 16 ticks per us at 16 MHz
    CHECK(br_duty_to_ticks(1.5, 1000, 2000, 1) == 2000);
    CHECK(br_duty_to_ticks(-0.5, 1000, 2000, 1) == 1000);
    CHECK(br_duty_to_ticks(std::nan(""), 1000, 2000, 1) == 1000);
    CHECK(br_duty_to_ticks(0.5, 1100, 1940, 1) == 1520);     // the ESC factory range, after a calibration
    CHECK(br_duty_to_ticks(0.001, 1000, 2000, 1) == 1001);
    CHECK(br_duty_to_ticks(0.0004, 1000, 2000, 1) == 1000);  // below half a tick: rounds down

    // INA226: 2.5 uV per shunt count, 1.25 mV per bus count
    CHECK(std::fabs(br_ina226_amps(1, 0.002) - 1.25e-3) < 1e-12);
    CHECK(std::fabs(br_ina226_amps(-1, 0.002) + 1.25e-3) < 1e-12);
    CHECK(std::fabs(br_ina226_amps(8000, 0.002) - 10.0) < 1e-9);       // 8000 * 2.5 uV = 20 mV, / 2 mOhm = 10 A
    CHECK(std::fabs(br_ina226_amps(32767, 0.002) - 40.95875) < 1e-9);  // full scale 81.9175 mV
    CHECK(std::fabs(br_ina226_amps(8000, 0.1) - 0.2) < 1e-12);         // the stock 0.1 Ohm shunt: 20 mV / 0.1 Ohm
    CHECK(std::fabs(br_ina226_volts(1) - 1.25e-3) < 1e-15);
    CHECK(std::fabs(br_ina226_volts(9600) - 12.0) < 1e-9);
    CHECK(std::fabs(br_ina226_volts(0x7FFF) - 40.95875) < 1e-9);

    // DS18B20 datasheet table (12 bit, 1/16 degC per count)
    CHECK(br_ds18b20_c(0x0191) == 25.0625);
    CHECK(br_ds18b20_c(static_cast<int16_t>(0xFF5E)) == -10.125);
    CHECK(br_ds18b20_c(0x07D0) == 125.0);
    CHECK(br_ds18b20_c(0x0550) == 85.0);
    CHECK(br_ds18b20_c(0x00A2) == 10.125);
    CHECK(br_ds18b20_c(0x0008) == 0.5);
    CHECK(br_ds18b20_c(0x0000) == 0.0);
    CHECK(br_ds18b20_c(static_cast<int16_t>(0xFFF8)) == -0.5);
    CHECK(br_ds18b20_c(static_cast<int16_t>(0xFE6F)) == -25.0625);
    CHECK(br_ds18b20_c(static_cast<int16_t>(0xFC90)) == -55.0);

    // CRC-8 (Dallas): catalogue check value of "123456789", and the example scratchpad of the datasheet
    CHECK(br_crc8_maxim(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0xA1);
    uint8_t sp[9] = {0x50, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0x1C};
    CHECK(br_crc8_maxim(sp, 8) == 0x1C);
    CHECK(br_crc8_maxim(sp, 9) == 0);
    double tc = -1.0;
    CHECK(br_ds18b20_parse(sp, &tc) == 1);   // 85.0 degC is the power-on value: refused
    uint8_t sp2[9] = {0x91, 0x01, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0};
    sp2[8] = br_crc8_maxim(sp2, 8);
    CHECK(br_ds18b20_parse(sp2, &tc) == 0 && tc == 25.0625);
    sp2[3] ^= 0x04;   // one flipped bit
    CHECK(br_ds18b20_parse(sp2, &tc) == 1);

    // speed
    CHECK(std::fabs(br_period_to_rpm(1600000, 16e6, 1) - 600.0) < 1e-9);     // 0.1 s per mark
    CHECK(std::fabs(br_period_to_rpm(1600000, 16e6, 2) - 300.0) < 1e-9);     // two marks per revolution
    CHECK(std::fabs(br_period_to_rpm(160000, 16e6, 1) - 6000.0) < 1e-9);
    CHECK(br_period_to_rpm(0, 16e6, 1) == 0.0);
    br_config c;
    br_config_default(&c);
    br_speed sp_;
    br_speed_init(&sp_);
    uint32_t ts = 0xFFFFF000u;   // the 32 bit counter wraps during this test
    CHECK(br_speed_rpm(&sp_, &c, ts) == 0.0);
    br_speed_edge(&sp_, &c, ts);
    CHECK(br_speed_rpm(&sp_, &c, ts + 100) == 0.0);   // one edge is not a speed
    for (int i = 0; i < 5; ++i) { ts += 160000; br_speed_edge(&sp_, &c, ts); }
    CHECK(std::fabs(br_speed_rpm(&sp_, &c, ts + 10) - 6000.0) < 1e-6);
    // an edge 1000 counts after the last is a glitch (960000 rpm): ignored, speed unchanged
    br_speed_edge(&sp_, &c, ts + 1000);
    CHECK(sp_.n_rejected == 1 && std::fabs(br_speed_rpm(&sp_, &c, ts + 2000) - 6000.0) < 1e-6);
    // the speed halves: first order filter, 6000 + 0.3 * (3000 - 6000) = 5100
    ts += 320000;
    br_speed_edge(&sp_, &c, ts);
    CHECK(std::fabs(br_speed_rpm(&sp_, &c, ts) - 5100.0) < 1e-6);
    // no edge for 0.4 s: still the last speed; after 0.6 s: 0, and it stays 0 even when the counter laps
    CHECK(br_speed_rpm(&sp_, &c, ts + 6400000) > 0.0);
    CHECK(br_speed_rpm(&sp_, &c, ts + 9600000) == 0.0);
    CHECK(br_speed_rpm(&sp_, &c, ts + 9600000u + 0x80000000u) == 0.0);
    CHECK(br_speed_rpm(&sp_, &c, ts) == 0.0);
    // it restarts from the next two edges
    ts += 20000000;
    br_speed_edge(&sp_, &c, ts);
    CHECK(br_speed_rpm(&sp_, &c, ts) == 0.0);
    ts += 160000;
    br_speed_edge(&sp_, &c, ts);
    CHECK(std::fabs(br_speed_rpm(&sp_, &c, ts) - 6000.0) < 1e-6);
    // with two marks per revolution the same edges mean half the speed
    c.marks_per_rev = 2;
    br_speed_init(&sp_);
    br_speed_edge(&sp_, &c, 0);
    br_speed_edge(&sp_, &c, 160000);
    CHECK(std::fabs(br_speed_rpm(&sp_, &c, 160000) - 3000.0) < 1e-6);

    br_config d;
    br_config_default(&d);
    CHECK(d.pulse_min_us == 1000.0 && d.pulse_max_us == 2000.0 && d.cmd_timeout_ms == 500);
    CHECK(d.duty_max > 0.0 && d.duty_max <= 1.0 && d.fall_step_trip >= d.fall_step);
}

}  // namespace

int main() {
    std::printf("test_bridge: bench bridge core against the C++ protocol library\n");
    test_protocol_decode();
    test_encode_to_c();
    test_range_refused();
    test_telemetry();
    test_framer();
    test_supervisor();
    test_supervisor_no_temperature_sensor();
    test_duty_limited();
    test_bridge_path();
    test_random();
    test_bridge_random();
    test_dc_conversions();
    test_dc_outputs();
    test_temperature_none_value();
    test_dc_bridge();
    test_dc_random();
    test_sampler();
    test_window_physics();
    test_window_acceptance();
    test_dc_random_window();
    test_conversions();
    std::printf("checks: %ld, random steps: %ld, failed: %ld\n", g_checks, g_random_steps, g_failed);
    if (g_failed != 0) {
        std::printf("FAILED\n");
        return 1;
    }
    std::printf("PASSED\n");
    return 0;
}

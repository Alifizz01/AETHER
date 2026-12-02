/* ASCII protocol of the bench bridge. Mirrors hardware/src/protocol.cpp:
 *   command    SET:DUTY=<number>[,U_BUS=<number>]
 *   telemetry  TLM:U_BUS=<%.2f>,I_DC=<%.3f>,RPM=<%.1f>,TEMP_C=<%.1f>,STATUS=<int>\n
 * <number> is digits with at most one dot ([0-9.]+ with the digit rules of the C++ to_float). */
#include <string.h>

#include "bridge_core.h"

static const double P10[23] = {1e0,  1e1,  1e2,  1e3,  1e4,  1e5,  1e6,  1e7,  1e8,  1e9,  1e10, 1e11,
                               1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22};

/* str.strip() whitespace of Python on ASCII: space, 0x09..0x0d, 0x1c..0x1f */
static int is_space(uint8_t c) { return c == ' ' || (c >= 0x09 && c <= 0x0d) || (c >= 0x1c && c <= 0x1f); }

/* digits [. digits], at least one digit, at most one dot. Returns 0 on success.
 * Up to 19 significant digits are used. Up to 15 significant digits and an exponent within 1e-22
 * give the correctly rounded double (one exact division), like std::from_chars.
 * simplification: beyond 19 significant digits the result may differ in the last bits. */
static int parse_number(const char *s, size_t n, double *out) {
    uint64_t mant = 0;
    int nsig = 0, digits = 0, seen_dot = 0, frac = 0, dropped = 0;
    for (size_t i = 0; i < n; i++) {
        const char c = s[i];
        if (c == '.') {
            if (seen_dot) return 1;
            seen_dot = 1;
            continue;
        }
        if (c < '0' || c > '9') return 1;
        digits++;
        if (nsig >= 19) {
            if (!seen_dot) dropped++;
        } else {
            mant = mant * 10u + (uint64_t)(c - '0');
            if (mant != 0) nsig++;
            if (seen_dot) frac++;
        }
    }
    if (digits == 0) return 1;
    double v = (double)mant;
    int e = dropped - frac;
    while (e < -22) { v /= P10[22]; e += 22; }
    while (e > 22) { v *= P10[22]; e -= 22; }
    if (e < 0) v /= P10[-e];
    else if (e > 0) v *= P10[e];
    *out = v;
    return 0;
}

static size_t run_of_number_chars(const char *s, size_t n) {
    size_t k = 0;
    while (k < n && ((s[k] >= '0' && s[k] <= '9') || s[k] == '.')) k++;
    return k;
}

int br_decode_command(const char *s, size_t n, br_command *out) {
    size_t i;
    for (i = 0; i < n; i++)
        if ((uint8_t)s[i] > 127u) return BR_E_NONASCII;
    size_t a = 0, b = n;
    while (a < b && is_space((uint8_t)s[a])) a++;
    while (b > a && is_space((uint8_t)s[b - 1])) b--;
    const char *p = s + a;
    size_t len = b - a;

    static const char K1[] = "SET:DUTY=";
    static const char K2[] = ",U_BUS=";
    const size_t l1 = sizeof K1 - 1, l2 = sizeof K2 - 1;
    if (len < l1 || memcmp(p, K1, l1) != 0) return BR_E_FORMAT;
    p += l1;
    len -= l1;
    size_t dn = run_of_number_chars(p, len);
    if (dn == 0) return BR_E_FORMAT;
    const char *duty_s = p;
    p += dn;
    len -= dn;
    const char *u_s = NULL;
    size_t un = 0;
    if (len != 0) {
        if (len < l2 || memcmp(p, K2, l2) != 0) return BR_E_FORMAT;
        p += l2;
        len -= l2;
        un = run_of_number_chars(p, len);
        if (un == 0 || un != len) return BR_E_FORMAT;
        u_s = p;
    }
    br_command c;
    if (parse_number(duty_s, dn, &c.duty) != 0) return BR_E_NUMBER;
    c.u_bus = 24.0;
    if (u_s != NULL && parse_number(u_s, un, &c.u_bus) != 0) return BR_E_NUMBER;
    *out = c;
    return BR_OK;
}

int br_command_check(const br_command *c) {
    /* written so that nan fails every test */
    if (!(c->duty >= 0.0 && c->duty <= 1.0)) return BR_E_RANGE;
    if (!(c->u_bus >= 0.0 && c->u_bus <= 1e6)) return BR_E_RANGE;
    return BR_OK;
}

void br_rx_init(br_rx *rx) { memset(rx, 0, sizeof *rx); }

int br_rx_feed(br_rx *rx, uint8_t byte, br_command *out) {
    if (byte != '\n') {
        if (rx->len < BR_LINE_MAX) rx->buf[rx->len++] = byte;
        else rx->overflow = 1;
        return 0;
    }
    const uint32_t len = rx->len, over = rx->overflow;
    rx->len = 0;
    rx->overflow = 0;
    if (over) {
        rx->n_overflow++;
        return 0;
    }
    if (len == 0) return 0;
    br_command c;
    if (br_decode_command((const char *)rx->buf, len, &c) != BR_OK || br_command_check(&c) != BR_OK) {
        rx->n_bad++;
        return 0;
    }
    rx->n_ok++;
    *out = c;
    return 1;
}

/* ------------------------------------------------------------------ formatter */
static size_t put_str(char *out, size_t cap, size_t pos, const char *s) {
    while (*s != '\0') {
        if (pos >= cap) return (size_t)-1;
        out[pos++] = *s++;
    }
    return pos;
}

/* Python format(x, ".<prec>f") without printf: the exact binary value m * 2^e is scaled by 10^prec
 * in integers and rounded half to even, so ties come out as Python writes them (0.125 -> "0.12").
 * prec 1..3. Returns the new position or (size_t)-1. */
static size_t put_fixed(char *out, size_t cap, size_t pos, double x, unsigned prec) {
    uint64_t bits;
    memcpy(&bits, &x, sizeof bits);
    const int neg = (int)(bits >> 63);
    const int be = (int)((bits >> 52) & 0x7FFu);
    const uint64_t frac = bits & 0xFFFFFFFFFFFFFull;
    if (be == 0x7FF) {
        if (frac != 0) return put_str(out, cap, pos, "nan");
        return put_str(out, cap, pos, neg ? "-inf" : "inf");
    }
    uint64_t m = frac;
    int e = -1074;
    if (be != 0) {
        m |= 1ull << 52;
        e = be - 1075;
    }
    uint64_t scale = 1;
    for (unsigned k = 0; k < prec; k++) scale *= 10u;
    const uint64_t p = m * scale; /* m < 2^53, scale <= 1000: below 2^63 */
    uint64_t q;
    if (e > 0) return (size_t)-1; /* x >= 2^53, not printable here */
    if (e == 0) {
        q = p;
    } else if (-e >= 64) {
        q = 0;
    } else {
        const int k = -e;
        q = p >> k;
        const uint64_t r = p & ((1ull << k) - 1u);
        const uint64_t half = 1ull << (k - 1);
        if (r > half || (r == half && (q & 1u))) q++;
    }
    char digits[24];
    unsigned nd = 0;
    do {
        digits[nd++] = (char)('0' + (int)(q % 10u));
        q /= 10u;
    } while (q != 0);
    while (nd < prec + 1u) digits[nd++] = '0';
    if (neg) {
        if (pos >= cap) return (size_t)-1;
        out[pos++] = '-';
    }
    while (nd > 0) {
        if (pos >= cap) return (size_t)-1;
        out[pos++] = digits[--nd];
        if (nd == prec && prec > 0) {
            if (pos >= cap) return (size_t)-1;
            out[pos++] = '.';
        }
    }
    return pos;
}

static size_t put_uint(char *out, size_t cap, size_t pos, uint32_t v) {
    char d[11];
    unsigned nd = 0;
    do {
        d[nd++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v != 0);
    while (nd > 0) {
        if (pos >= cap) return (size_t)-1;
        out[pos++] = d[--nd];
    }
    return pos;
}

size_t br_format_telemetry(char *out, size_t cap, double u_bus, double i_dc, double rpm, double temp_c,
                           uint32_t status) {
    size_t p = 0;
    p = put_str(out, cap, p, "TLM:U_BUS=");
    if (p != (size_t)-1) p = put_fixed(out, cap, p, u_bus, 2);
    if (p != (size_t)-1) p = put_str(out, cap, p, ",I_DC=");
    if (p != (size_t)-1) p = put_fixed(out, cap, p, i_dc, 3);
    if (p != (size_t)-1) p = put_str(out, cap, p, ",RPM=");
    if (p != (size_t)-1) p = put_fixed(out, cap, p, rpm, 1);
    if (p != (size_t)-1) p = put_str(out, cap, p, ",TEMP_C=");
    if (p != (size_t)-1) p = put_fixed(out, cap, p, temp_c, 1);
    if (p != (size_t)-1) p = put_str(out, cap, p, ",STATUS=");
    if (p != (size_t)-1) p = put_uint(out, cap, p, status);
    if (p != (size_t)-1) p = put_str(out, cap, p, "\n");
    return p == (size_t)-1 ? 0 : p;
}

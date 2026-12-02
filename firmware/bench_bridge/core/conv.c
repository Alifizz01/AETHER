/* Conversions of the bench bridge: ESC pulse, INA226, DS18B20, speed signal, and the defaults. */
#include <string.h>

#include "bridge_core.h"

/* The hard maximum duty can be overridden at build time (build.ps1 -Calibration) for the ESC throttle
 * calibration only (with BR_DEFAULT_V_MIN 0). Never flash that build for anything else. */
#ifndef BR_DEFAULT_DUTY_MAX
#define BR_DEFAULT_DUTY_MAX 0.30
#endif
/* The calibration build also drops the undervoltage limit: the ESC is powered AFTER the high pulse starts. */
#ifndef BR_DEFAULT_V_MIN
#define BR_DEFAULT_V_MIN 9.0
#endif

void br_config_default(br_config *c) {
    memset(c, 0, sizeof *c);
    /* safety limits: conservative guesses for a 2212 920 kV motor on 3S (12.6 V) with a 20 A ESC */
    c->i_max_a = 4.0;             /* A. The first spin runs with the supply limited to 1 A, so this never trips there */
    c->v_max_v = 13.0;            /* V. 3S is 12.6 V full; regeneration spikes show up here (INA226 dies above 36 V) */
    c->v_min_v = BR_DEFAULT_V_MIN; /* 9.0 V. 3S ESC cutoff is 9.0 V in the manual; below it the supply is sagging */
    c->temp_max_c = 80.0;         /* degC, winding insulation limit is not known for this motor: lower it if in doubt */
    c->rpm_max = 8000.0;          /* rpm, ideal free speed is 920 rpm/V * 12 V = 11040 rpm (computed, not measured) */
    c->sensor_fail_ticks = 3;     /* ticks of 10 ms */
    c->temp_stale_ms = 3000;      /* ms, the DS18B20 is read about once per second */
    /* throttle path */
    c->duty_max = BR_DEFAULT_DUTY_MAX; /* 0.30: first spin limit, raise it step by step on the bench */
    c->rise_step = 0.005;         /* duty per 10 ms tick: 0.5 per second */
    c->fall_step = 0.010;         /* duty per tick: full scale (0.3) in 300 ms */
    c->fall_step_trip = 0.050;    /* duty per tick: the fastest allowed, 0.3 to 0 in 60 ms. Check the regeneration spike */
    c->cmd_timeout_ms = 500;      /* ms. The PC shadow run default is 0.5 s per tick: use dt below 0.5 s or raise this */
    c->arm_hold_ms = 1000;        /* ms of 0 throttle after the arming command */
    /* ESC pulse */
    c->pulse_min_us = 1000.0;     /* us, ESCs need calibration */
    c->pulse_max_us = 2000.0;     /* us */
    /* INA226 */
    c->shunt_ohm = 0.002;         /* ohm, planned 20 A module */
    /* speed */
    c->marks_per_rev = 1;
    c->counts_per_s = 16000000.0; /* Hz, HSI 16 MHz, timer prescaler 1 */
    c->speed_timeout_s = 0.5;     /* s: speeds below 120 rpm with one mark read 0 */
    c->speed_filter_alpha = 0.3;
    c->speed_glitch_rpm = 30000.0;
}

uint32_t br_duty_to_ticks(double duty, double min_us, double max_us, double ticks_per_us) {
    if (!(duty > 0.0)) duty = 0.0; /* nan and negative */
    if (duty > 1.0) duty = 1.0;
    const double t = (min_us + duty * (max_us - min_us)) * ticks_per_us;
    if (!(t > 0.0)) return 0;
    if (t > 4.0e9) return 4000000000u;
    return (uint32_t)(t + 0.5);
}

double br_ina226_volts(uint16_t raw) { return (double)raw * 1.25e-3; }

double br_ina226_amps(int16_t raw, double shunt_ohm) { return (double)raw * 2.5e-6 / shunt_ohm; }

double br_ds18b20_c(int16_t raw) { return (double)raw / 16.0; }

uint8_t br_crc8_maxim(const uint8_t *p, size_t n) {
    uint8_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        uint8_t b = p[i];
        for (int k = 0; k < 8; k++) {
            const uint8_t mix = (uint8_t)((crc ^ b) & 1u);
            crc >>= 1;
            if (mix) crc ^= 0x8Cu;
            b >>= 1;
        }
    }
    return crc;
}

int br_ds18b20_parse(const uint8_t sp[9], double *temp_c) {
    if (br_crc8_maxim(sp, 9) != 0) return 1;
    const int16_t raw = (int16_t)(uint16_t)((uint16_t)sp[0] | ((uint16_t)sp[1] << 8));
    if (raw == 0x0550) return 1; /* 85.0 degC is the power-on value: the conversion had not finished */
    *temp_c = br_ds18b20_c(raw);
    return 0;
}

/* ------------------------------------------------------------------ speed */
double br_period_to_rpm(uint32_t period_counts, double counts_per_s, uint32_t marks_per_rev) {
    if (period_counts == 0 || marks_per_rev == 0) return 0.0;
    return 60.0 * counts_per_s / ((double)period_counts * (double)marks_per_rev);
}

void br_speed_init(br_speed *sp) { memset(sp, 0, sizeof *sp); }

void br_speed_edge(br_speed *sp, const br_config *c, uint32_t ts) {
    if (!sp->have_last) {
        sp->last_ts = ts;
        sp->have_last = 1;
        return;
    }
    const uint32_t period = ts - sp->last_ts;
    const double raw = br_period_to_rpm(period, c->counts_per_s, c->marks_per_rev);
    /* period 0 gives raw 0 which would also be a glitch: reject both a too fast and a zero period */
    if (period == 0 || raw > c->speed_glitch_rpm) {
        sp->n_rejected++;
        return;
    }
    if (!sp->have_rpm) sp->rpm = raw;
    else sp->rpm += c->speed_filter_alpha * (raw - sp->rpm);
    sp->have_rpm = 1;
    sp->last_ts = ts;
}

double br_speed_rpm(br_speed *sp, const br_config *c, uint32_t now_ts) {
    if (!sp->have_last) return 0.0;
    const double since_s = (double)(uint32_t)(now_ts - sp->last_ts) / c->counts_per_s;
    if (since_s > c->speed_timeout_s) {
        /* sticky: a 32 bit counter that wraps must not make an old edge look recent */
        sp->have_last = 0;
        sp->have_rpm = 0;
        sp->rpm = 0.0;
        return 0.0;
    }
    return sp->have_rpm ? sp->rpm : 0.0;
}

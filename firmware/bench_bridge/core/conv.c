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
    /* profile: ESC, with the DS18B20 and the speed edges. The DC motor fields are harmless defaults here. */
    c->profile = BR_PROFILE_ESC;
    c->temp_sensor_present = 1;
    c->speed_source = BR_SPEED_EDGES;
    c->vref_v = 3.3;
    c->bus_divider = 1.0;
    c->emf_divider = 1.0;
    c->emf_duty_max = 0.90;
    c->on_duty_min = 0.15;
    c->pwm_hz = 20000.0;
    c->emf_method = BR_EMF_WINDOW;
    c->emf_window_period_ms = 100;
    c->emf_window_ms = 2;
    c->emf_window_tol_v = 0.15;
    c->emf_hold_ms = 250;
    c->emf_zero_counts = 3.0;
    c->on_sample_div = 4;
    c->driver_coasts = 1;
}

/* Bench v0: brushed DC motor, driver board from the parts box, 5 V (USB power bank) or about 6 V (four AA cells).
 * Every value below is a GUESS for a small toy motor and has to be tuned on the bench. */
void br_config_default_dcmotor(br_config *c) {
    br_config_default(c);
    c->profile = BR_PROFILE_DCMOTOR;
    c->temp_sensor_present = 0;            /* no temperature sensor on this bench */
    c->speed_source = BR_SPEED_BACKEMF;
    c->ke_v_s_per_rad = 0.0;               /* NOT SET: the back-EMF speed reads 0 rpm until the owner sets a ke he has found */
    /* limits */
    c->i_max_a = 0.2;                      /* A. With the 1 ohm shunt that is 0.2 V of ground shift at the limit: the TB6612 data sheet allows -0.2 V on its inputs (DRV8833: -0.3 V). See the shunt rule in BRIDGE.md */
    c->v_max_v = 7.5;                      /* V. Four fresh AA cells are about 6.4 V open circuit, a USB power bank 5.0 to 5.3 V */
    c->v_min_v = 4.0;                      /* V, only while a throttle is applied. A loaded USB power bank or tired cells sag to about 4.5 V */
    c->rpm_max = 20000.0;                  /* rpm, a guess for a small toy motor, only used when a speed source is on */
    /* throttle path */
    c->duty_max = 0.50;                    /* first runs stay at half of the supply voltage */
    c->rise_step = 0.005;                  /* duty per 10 ms tick: 0.5 per second */
    c->fall_step = 0.010;                  /* duty per tick: 0.5 to 0 in 0.5 s */
    c->fall_step_trip = 0.050;             /* duty per tick. The DC output is undriven at once on a trip, this only paces the reported output */
    /* ADC conversions */
    c->shunt_ohm = 1.0;                    /* ohm, low-side shunt between the driver ground and the supply ground */
    c->vref_v = 3.3;                       /* V, nominal. Measure the 3V3 pin of the board and set it */
    c->bus_divider = 3.0;                  /* 20 kohm over 10 kohm: 9.9 V full scale, so the 7.5 V limit can be seen */
    c->emf_divider = 3.0;                  /* same divider on the motor terminal */
    c->emf_duty_max = 0.90;                /* highest duty at which a back-EMF window is taken (the window itself works at any duty) */
    c->emf_method = BR_EMF_WINDOW;         /* a window of coast, not a sample in each PWM off-time: see BRIDGE.md, "Back-EMF" */
    c->emf_window_period_ms = 100;         /* ms between windows */
    c->emf_window_ms = 2;                  /* ms of coast per window: 2 % of the mean duty. A guess: L * I / (U + E) of a small motor is 5 to 200 us */
    c->emf_window_tol_v = 0.15;            /* V, guess: about ten times the ADC noise and the speed change within 1 ms */
    c->emf_hold_ms = 250;                  /* ms, a valid estimate is used for at most this long */
    c->emf_zero_counts = 3.0;              /* counts, guess: the clamp reads 0 to 2 */
    c->on_duty_min = 0.15;                 /* guess: on-time 7.5 us at 20 kHz, one conversion of current then bus voltage */
    c->pwm_hz = 20000.0;
    c->i_report_scaled = 0;
    br_dc_driver_preset(c, BR_DRV_DRV8833);
}

/* How each driver family is wired to the four outputs (PWM pin, dir1, dir2, en). All rest levels are 0: a floating
 * or reset output must leave every driver undriven, and the firmware starts with all four pins low. */
void br_dc_driver_preset(br_config *c, int family) {
    c->dir1_rest = c->dir2_rest = c->en_rest = 0;
    c->dir1_run = c->dir2_run = c->en_run = 0;
    c->driver_coasts = 1;
    switch (family) {
        case BR_DRV_L9110:   /* PWM -> A-IA, dir1 -> A-IB held low. dir2 and en unused. IA = IB = low gives OA = OB = low in the data sheet: a BRAKE, no coast state */
            c->driver_coasts = 0;
            break;
        case BR_DRV_L298N:   /* PWM -> ENA (jumper removed), dir1 -> IN1 high, dir2 -> IN2 low. en unused */
            c->dir1_run = 1;
            break;
        case BR_DRV_TB6612:  /* coast style: PWM -> AIN1, dir1 -> AIN2 low, dir2 -> PWMA high, en -> STBY high */
            c->dir2_run = 1;
            c->en_run = 1;
            break;
        default:             /* BR_DRV_DRV8833: PWM -> xIN1, dir1 -> xIN2 low, en -> nSLEEP high */
            c->en_run = 1;
            break;
    }
}

void br_dc_outputs(const br_config *c, int driving, br_dc_levels *out) {
    out->pwm_active = driving ? 1 : 0;
    out->dir1 = (uint8_t)((driving ? c->dir1_run : c->dir1_rest) ? 1 : 0);
    out->dir2 = (uint8_t)((driving ? c->dir2_run : c->dir2_rest) ? 1 : 0);
    out->en = (uint8_t)((driving ? c->en_run : c->en_rest) ? 1 : 0);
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

/* ------------------------------------------------------------------ DC motor profile conversions */
double br_adc_volts(double counts, double vref_v) { return counts * vref_v / BR_ADC_FULL_SCALE; }

double br_dc_bus_v(double counts, const br_config *c) {
    return (br_adc_volts(counts, c->vref_v) - c->bus_offset_v) * c->bus_divider;
}

double br_dc_current_a(double counts, const br_config *c) {
    return (br_adc_volts(counts, c->vref_v) - c->i_offset_v) / c->shunt_ohm;
}

double br_dc_motor_v(double counts, const br_config *c) {
    /* at or below emf_zero_counts the pin is clamped at the driver's diode: no information, and the offset must not be added to it */
    if (!(counts > c->emf_zero_counts)) return 0.0;
    return br_adc_volts(counts, c->vref_v) * c->emf_divider + c->emf_offset_v;
}

double br_emf_to_rpm(double emf_v, double ke_v_s_per_rad) {
    /* simplification: ke is one number for both directions and all temperatures; the speed is only as good as it */
    if (!(ke_v_s_per_rad > 0.0) || !(emf_v > 0.0)) return 0.0;
    return emf_v / ke_v_s_per_rad * 60.0 / 6.283185307179586;
}

uint32_t br_pwm_period_ticks(const br_config *c) {
    if (!(c->pwm_hz > 0.0) || !(c->counts_per_s > 0.0)) return 800;   /* 20 kHz at 16 MHz */
    const double t = c->counts_per_s / c->pwm_hz;
    if (t < 2.0) return 2;
    if (t > 4.0e9) return 4000000000u;
    return (uint32_t)(t + 0.5);
}

uint32_t br_duty_to_compare(double duty, uint32_t period_ticks) {
    if (!(duty > 0.0)) return 0;                 /* nan and negative */
    if (duty >= 1.0) return period_ticks;
    return (uint32_t)(duty * (double)period_ticks + 0.5);
}

/* ------------------------------------------------------------------ DC profile sampling plan */
void br_sampler_init(br_sampler *s) { memset(s, 0, sizeof *s); }

br_plan br_sampler_event(br_sampler *s, const br_config *c, int request, int *started) {
    br_plan p = {0, 0, 0};
    *started = 0;
    if (!s->active && request && c->emf_method == BR_EMF_WINDOW && c->driver_coasts) {
        double w = (double)c->emf_window_ms * c->pwm_hz / 1000.0 + 0.5;
        if (!(w >= 4.0)) w = 4.0;
        if (w > 100000.0) w = 100000.0;
        s->win_total = (uint32_t)w;
        s->ev = 0;
        s->active = 1;
        *started = 1;
    }
    if (s->active) {
        /* events 0 .. W-1 write compare 0 (loaded one event later: the periods 1 .. W are off). Event W writes the commanded
         * compare again, but its own period is still off: the second terminal sample is taken there, and no current sample in
         * any event of the window, because the periods of the window have no on-time. */
        if (s->ev < s->win_total) {
            p.output_off = 1;
            if (s->ev == s->win_total / 2u) p.sample_win = 1;
        } else {
            p.sample_win = 2;
            s->active = 0;
        }
        s->ev++;
        s->div = 0;
        s->off_armed = 0;
        return p;
    }
    if (++s->div >= c->on_sample_div) {
        s->div = 0;
        p.sample_on = 1;
        s->off_armed = c->emf_method == BR_EMF_IN_PWM;
    }
    return p;
}

int br_sampler_cc1(br_sampler *s) {
    if (!s->off_armed) return 0;
    s->off_armed = 0;
    return 1;
}

/* The bridge logic of one control tick, shared by main.c (on the chip) and the PC tests / simulation. */
#include <string.h>

#include "bridge_core.h"

void br_bridge_init_profile(br_bridge *b, uint32_t boot_info_bits, double ticks_per_us, int profile) {
    memset(b, 0, sizeof *b);
    if (profile == BR_PROFILE_DCMOTOR) br_config_default_dcmotor(&b->cfg);
    else br_config_default(&b->cfg);
    br_sup_init(&b->sup, boot_info_bits);
    br_rx_init(&b->rx);
    br_speed_init(&b->spd);
    b->cmd.u_bus_v = 24.0;
    b->ticks_per_us = ticks_per_us;
    b->meas.temp_age_ms = 0xFFFFFFFFu;
    b->pulse_ticks = br_duty_to_ticks(0.0, b->cfg.pulse_min_us, b->cfg.pulse_max_us, ticks_per_us);
    br_dc_outputs(&b->cfg, 0, &b->dc);          /* undriven */
}

void br_bridge_init(br_bridge *b, uint32_t boot_info_bits, double ticks_per_us) {
    br_bridge_init_profile(b, boot_info_bits, ticks_per_us, BR_PROFILE_ESC);
}

int br_bridge_feed(br_bridge *b, uint8_t byte, uint32_t now_ms) {
    br_command c;
    if (!br_rx_feed(&b->rx, byte, &c)) return 0;
    b->cmd.seq++;
    b->cmd.t_ms = now_ms;
    b->cmd.duty = c.duty;
    b->cmd.u_bus_v = c.u_bus;
    if (b->pending < BR_MAX_PENDING) b->pending++;
    else b->reply_dropped++;
    return 1;
}

void br_bridge_tick(br_bridge *b, uint32_t now_ms, const br_inputs *in) {
    if (in->ina_ok) {
        b->last_u = in->u_bus_v;
        b->last_i = in->i_dc_a;
    }
    if (in->temp_new) {
        b->last_temp = in->temp_c;
        b->temp_good_ms = now_ms;
        b->have_temp = 1;
    }
    b->meas.ina_ok = in->ina_ok;
    b->meas.u_bus_v = b->last_u;
    b->meas.i_dc_a = b->last_i;
    b->meas.rpm = in->rpm;
    b->meas.temp_c = b->last_temp;
    b->meas.temp_age_ms = b->have_temp ? (uint32_t)(now_ms - b->temp_good_ms) : 0xFFFFFFFFu;
    br_sup_step(&b->sup, &b->cfg, now_ms, &b->cmd, &b->meas);
    b->i_report = b->last_i;
    if (b->cfg.profile == BR_PROFILE_DCMOTOR) {
        /* the DC output is driven only while RUNNING: a trip, a disarm or a timeout leaves the motor undriven at once */
        br_dc_outputs(&b->cfg, b->sup.state == BR_RUNNING, &b->dc);
        b->pwm_compare = b->dc.pwm_active ? br_duty_to_compare(b->sup.out, br_pwm_period_ticks(&b->cfg)) : 0;
        if (b->cfg.i_report_scaled) b->i_report = b->sup.out * b->last_i;
    }
    b->pulse_ticks = br_duty_to_ticks(b->sup.out, b->cfg.pulse_min_us, b->cfg.pulse_max_us, b->ticks_per_us);
}

void br_bridge_tick_dc(br_bridge *b, uint32_t now_ms, const br_adc_raw *raw, double edge_rpm) {
    const br_config *c = &b->cfg;
    const double duty = b->sup.out;      /* the duty that was applied during the tick that just ended */
    const int was_running = b->sup.state == BR_RUNNING;
    br_inputs in;
    memset(&in, 0, sizeof in);
    /* no sample at all (timer or ADC not running) is as bad as a time out */
    in.ina_ok = raw->faults == 0 && raw->n_on > 0;
    in.u_bus_v = b->last_u;
    in.i_dc_a = b->last_i;
    /* on-time values: valid at duty 0 (the current should read about 0) and from on_duty_min up; in between the
     * on-time is too short for a conversion and the last values are held (ceiling: no current limit check there) */
    if (in.ina_ok && (duty <= 0.0 || duty >= c->on_duty_min)) {
        in.u_bus_v = br_dc_bus_v((double)raw->sum_bus / (double)raw->n_on, c);
        in.i_dc_a = br_dc_current_a((double)raw->sum_cur / (double)raw->n_on, c);
    }
    /* back-EMF. An estimate is valid only when it was measured with the driver coasting, in this firmware's own window (or, for
     * BR_EMF_IN_PWM, in a PWM off-time), and only for a limited time; while it is not valid the speed is exactly 0. */
    if (c->emf_method == BR_EMF_IN_PWM) {
        b->emf_valid = c->driver_coasts && raw->faults == 0 && raw->n_off > 0 && duty <= c->emf_duty_max;
        if (b->emf_valid) b->emf_v = br_dc_motor_v((double)raw->sum_emf / (double)raw->n_off, c);
    } else {
        if (raw->win_done) {
            int ok = was_running && b->win_expected && c->driver_coasts && raw->faults == 0 && raw->win_n > 0;
            if (ok) {
                const double v1 = br_dc_motor_v((double)raw->win_sum1 / (double)raw->win_n, c);
                const double v2 = br_dc_motor_v((double)raw->win_sum2 / (double)raw->win_n, c);
                const double d = v1 > v2 ? v1 - v2 : v2 - v1;
                /* a clamped terminal reads 0: no information. Two samples that disagree: the current had not decayed yet */
                ok = v1 > 0.0 && v2 > 0.0 && d <= c->emf_window_tol_v;
                if (ok) {
                    b->emf_v = 0.5 * (v1 + v2);
                    b->emf_good_ms = now_ms;
                }
            }
            b->emf_valid = ok;
            b->win_expected = 0;
        } else if (b->emf_valid && (uint32_t)(now_ms - b->emf_good_ms) > c->emf_hold_ms) {
            b->emf_valid = 0;
        }
        if (!was_running) b->emf_valid = 0;
    }
    if (c->speed_source == BR_SPEED_BACKEMF) in.rpm = b->emf_valid ? br_emf_to_rpm(b->emf_v, c->ke_v_s_per_rad) : 0.0;
    else if (c->speed_source == BR_SPEED_EDGES) in.rpm = edge_rpm;
    br_bridge_tick(b, now_ms, &in);

    /* the next window: only while RUNNING, at a duty that leaves room for it, when a speed is wanted from it, every emf_window_period_ms */
    b->win_request = 0;
    if (c->emf_method == BR_EMF_WINDOW && c->speed_source == BR_SPEED_BACKEMF && c->driver_coasts && c->ke_v_s_per_rad > 0.0 &&
        b->sup.state == BR_RUNNING && b->sup.out <= c->emf_duty_max && (uint32_t)(now_ms - b->win_last_ms) >= c->emf_window_period_ms) {
        b->win_request = 1;
        b->win_expected = 1;
        b->win_last_ms = now_ms;
    }
}

/* the protocol has no negative U_BUS or RPM, and the PC decoder rejects nan: such values print as 0 */
static double non_negative(double x) { return x >= 0.0 ? x : 0.0; }
static double finite_or_zero(double x) { return x == x ? x : 0.0; }

size_t br_bridge_reply(br_bridge *b, char *out, size_t cap) {
    /* a bench without a temperature sensor writes the "no sensor" value, never an invented temperature */
    const double temp = b->cfg.temp_sensor_present ? finite_or_zero(b->meas.temp_c) : BR_TEMP_NONE_C;
    while (b->pending > 0) {
        b->pending--;
        const size_t n = br_format_telemetry(out, cap, non_negative(b->meas.u_bus_v), finite_or_zero(b->i_report),
                                             non_negative(b->meas.rpm), temp, b->sup.status);
        if (n != 0) return n;
        b->reply_dropped++;
    }
    return 0;
}

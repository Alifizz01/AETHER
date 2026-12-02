/* The bridge logic of one control tick, shared by main.c (on the chip) and the PC tests / simulation. */
#include <string.h>

#include "bridge_core.h"

void br_bridge_init(br_bridge *b, uint32_t boot_info_bits, double ticks_per_us) {
    memset(b, 0, sizeof *b);
    br_config_default(&b->cfg);
    br_sup_init(&b->sup, boot_info_bits);
    br_rx_init(&b->rx);
    br_speed_init(&b->spd);
    b->cmd.u_bus_v = 24.0;
    b->ticks_per_us = ticks_per_us;
    b->meas.temp_age_ms = 0xFFFFFFFFu;
    b->pulse_ticks = br_duty_to_ticks(0.0, b->cfg.pulse_min_us, b->cfg.pulse_max_us, ticks_per_us);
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
    b->pulse_ticks = br_duty_to_ticks(b->sup.out, b->cfg.pulse_min_us, b->cfg.pulse_max_us, b->ticks_per_us);
}

/* the protocol has no negative U_BUS or RPM, and the PC decoder rejects nan: such values print as 0 */
static double non_negative(double x) { return x >= 0.0 ? x : 0.0; }
static double finite_or_zero(double x) { return x == x ? x : 0.0; }

size_t br_bridge_reply(br_bridge *b, char *out, size_t cap) {
    while (b->pending > 0) {
        b->pending--;
        const size_t n = br_format_telemetry(out, cap, non_negative(b->meas.u_bus_v), finite_or_zero(b->meas.i_dc_a),
                                             non_negative(b->meas.rpm), finite_or_zero(b->meas.temp_c), b->sup.status);
        if (n != 0) return n;
        b->reply_dropped++;
    }
    return 0;
}

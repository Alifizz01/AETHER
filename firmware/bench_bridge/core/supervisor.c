/* Safety supervisor of the bench bridge: a pure state machine, no hardware, no clock of its own.
 *
 *   DISARMED  after reset or after the link was lost. Output ramps down to 0 and stays 0.
 *   ARMING    a fresh command with duty exactly 0 arrived and nothing is wrong. Output 0 for arm_hold_ms.
 *   RUNNING   the output follows the command: capped at duty_max, rising by at most rise_step per tick,
 *             falling by at most fall_step per tick.
 *   TRIPPED   a limit was hit or a sensor failed. Latched. Output ramps to 0 by fall_step_trip per tick.
 *             Left only by a fresh command with duty exactly 0 once no cause is active and the output is 0.
 *
 * Transitions:
 *   any state       --cause active-->                      TRIPPED   (trip bits are ORed in, never cleared here)
 *   DISARMED/TRIPPED --new duty-0 command, no cause, out=0--> ARMING
 *   ARMING          --arm_hold_ms elapsed, command fresh--> RUNNING
 *   ARMING          --command stale-->                     DISARMED
 *   RUNNING         --command stale-->                     DISARMED  (info bit LINK_TIMEOUT)
 *
 * Every comparison against a limit is written as !(x <= limit) so that a nan trips instead of passing. */
#include "bridge_core.h"

static double dabs(double x) { return x < 0.0 ? -x : x; }

void br_sup_init(br_sup *s, uint32_t boot_info_bits) {
    s->state = BR_DISARMED;
    s->out = 0.0;
    s->trip_bits = 0;
    s->info_bits = boot_info_bits;
    s->status = boot_info_bits;
    s->seen_seq = 0;
    s->arm_start_ms = 0;
    s->ina_fail = 0;
}

void br_sup_step(br_sup *s, const br_config *c, uint32_t now_ms, const br_cmd *cmd, const br_meas *m) {
    const double dmax = (c->duty_max >= 0.0 && c->duty_max <= 1.0) ? c->duty_max : 0.0;

    /* 1. causes seen in this tick */
    uint32_t f = 0;
    if (m->ina_ok) s->ina_fail = 0;
    else if (s->ina_fail < 0xFFFFFFFFu) s->ina_fail++;
    if (s->ina_fail >= c->sensor_fail_ticks) f |= BR_ST_SENSOR_POWER;
    /* temp_sensor_present = 0 (bench without a temperature sensor): neither the sensor failure nor the temperature limit is armed */
    const int temp_fresh = m->temp_age_ms <= c->temp_stale_ms;
    if (c->temp_sensor_present && !temp_fresh) f |= BR_ST_SENSOR_TEMP;
    if (m->ina_ok) {
        if (!(dabs(m->i_dc_a) <= c->i_max_a)) f |= BR_ST_OVERCURRENT;
        if (!(m->u_bus_v <= c->v_max_v)) f |= BR_ST_OVERVOLTAGE;
        /* the bus is dead while the DC switch is open: only a throttle on a dead bus is a fault */
        if (s->out > 0.0 && !(m->u_bus_v >= c->v_min_v)) f |= BR_ST_UNDERVOLTAGE;
    }
    if (c->temp_sensor_present && temp_fresh && !(m->temp_c <= c->temp_max_c)) f |= BR_ST_OVERTEMP;
    if (!(m->rpm <= c->rpm_max)) f |= BR_ST_OVERSPEED;

    /* 2. state */
    const int have_cmd = cmd->seq != 0;
    const int fresh = have_cmd && (uint32_t)(now_ms - cmd->t_ms) <= c->cmd_timeout_ms;
    const int is_new = have_cmd && cmd->seq != s->seen_seq;

    if (f != 0) {
        s->trip_bits |= f;
        s->state = BR_TRIPPED;
    } else if (s->state == BR_DISARMED || s->state == BR_TRIPPED) {
        /* an arming command: new, fresh, duty exactly 0, and the output has already come down to 0 */
        if (is_new && fresh && cmd->duty == 0.0 && s->out == 0.0) {
            s->state = BR_ARMING;
            s->arm_start_ms = now_ms;
            s->trip_bits = 0;
            s->info_bits = 0;
        }
    } else if (s->state == BR_ARMING) {
        if (!fresh) s->state = BR_DISARMED;
        else if ((uint32_t)(now_ms - s->arm_start_ms) >= c->arm_hold_ms) s->state = BR_RUNNING;
    } else if (s->state == BR_RUNNING) {
        if (!fresh) {
            s->state = BR_DISARMED;
            s->info_bits |= BR_ST_LINK_TIMEOUT;
        }
    }

    /* 3. throttle: target, then the rate limits */
    double target = 0.0;
    if (s->state == BR_RUNNING) {
        target = cmd->duty;
        if (!(target >= 0.0)) target = 0.0;
        if (target > dmax) target = dmax;
    }
    if (target > s->out) {
        /* blind (the power sensor failed this tick): never rise */
        if (m->ina_ok && c->rise_step > 0.0) { /* a step of 0 or nan: the output cannot rise */
            const double up = s->out + c->rise_step;
            s->out = up < target ? up : target;
        }
    } else {
        const double step = s->state == BR_TRIPPED ? c->fall_step_trip : c->fall_step;
        const double down = s->out - step;
        /* a step of 0 or less (or nan) is a configuration error: fail safe, go straight to the target */
        s->out = (step > 0.0 && down > target) ? down : target;
    }
    if (s->out > dmax) s->out = dmax; /* configuration lowered while running */

    /* 4. status word */
    uint32_t st = s->info_bits;
    if (s->state == BR_TRIPPED) st |= s->trip_bits;
    if ((s->state == BR_DISARMED || s->state == BR_ARMING) && have_cmd && cmd->duty > 0.0) st |= BR_ST_NOT_ARMED;
    /* information, not latched: the PC asked for more than the hard maximum and the output is held at it */
    if (s->state == BR_RUNNING && have_cmd && cmd->duty > dmax) st |= BR_ST_DUTY_LIMITED;
    s->status = st;
    s->seen_seq = cmd->seq;
}

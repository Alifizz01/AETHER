/* AETHER bench bridge: PC throttle command over a serial line, servo pulse for a hobby ESC, telemetry back.
 *
 * Fixed 10 ms control tick. In every tick: take the serial bytes, take the speed edges, read the sensors,
 * run the bridge tick (supervisor and pulse width), write the pulse, send the answers, and only then kick
 * the watchdog. All decisions are in core/ (br_bridge_*, the same code the PC tests run); this file only
 * moves data between the hardware and that code.
 *
 * Two profiles (profile.h): ESC (brushless, INA226, DS18B20) and DC motor (H-bridge board, own ADC). The tick is the same.
 *
 * NOT RUN ON THE CHIP. It builds, that is all that is known. */
#include "core/bridge_core.h"
#include "hal/hal.h"
#include "pins.h"
#include "profile.h"

#define CONTROL_PERIOD_MS 10u
#define INA226_REG_SHUNT  0x01u
#define INA226_REG_BUS    0x02u
#define INA226_REG_MANUF  0xFEu    /* INA226 data sheet: Manufacturer ID register */
#define INA226_MANUF_ID   0x5449u  /* "TI", INA226 data sheet. The Die ID register (FFh) reads 0x2260 or 0x2261 and is not used */

/* Counters for the debugger (read them with a memory window, nothing prints them). */
volatile uint32_t dbg_ticks, dbg_late_ticks, dbg_max_tick_us, dbg_ina_errors, dbg_bad_crc;

static br_bridge bridge;

int main(void) {
    hal_init();

    const uint32_t boot_bits = hal_reset_was_watchdog() ? BR_ST_WDG_RESET : 0u;
#if BR_FW_PROFILE == BR_FW_ESC
    br_bridge_init(&bridge, boot_bits, (double)ESC_TICKS_PER_US);
    esc_pwm_set(bridge.pulse_ticks);
    i2c_init();
    ow_init();
#else
    br_bridge_init_profile(&bridge, boot_bits, (double)ESC_TICKS_PER_US, BR_PROFILE_DCMOTOR);
    br_dc_driver_preset(&bridge.cfg, BR_FW_DC_DRIVER);
    br_dc_outputs(&bridge.cfg, 0, &bridge.dc);
    dc_init(&bridge.cfg);
    dc_set(0, 0, bridge.dc.dir1, bridge.dc.dir2, bridge.dc.en, 0);
#endif
    uart_init();
    speed_capture_init();

    uint32_t led_count = 0;
#if BR_FW_PROFILE == BR_FW_ESC
    uint32_t ina_checks = 0, ina_id_bad = 0;
#endif

    hal_wdg_start();
    uint32_t next_tick = hal_millis() + CONTROL_PERIOD_MS;
    out_deadman_arm(hal_millis());

    for (;;) {
        /* serial bytes are taken as they come so that the receive ring never fills */
        for (int c; (c = uart_getc()) >= 0;) br_bridge_feed(&bridge, (uint8_t)c, hal_millis());
        const uint32_t now = hal_millis();
        if ((int32_t)(now - next_tick) < 0) {
            __asm volatile("wfi");     /* sleeps until the next interrupt: SysTick every 1 ms at the latest */
            continue;
        }
        const uint32_t t0 = hal_cycles();
        if ((int32_t)(now - next_tick) > (int32_t)CONTROL_PERIOD_MS) {
            dbg_late_ticks++;
            next_tick = now;           /* running late: do not try to catch up */
        }
        next_tick += CONTROL_PERIOD_MS;

        /* 1. speed edges: all edges since the last tick, then the rpm now (edges first, so now is never older than an edge) */
        for (uint32_t ts; speed_capture_pop(&ts);) br_speed_edge(&bridge.spd, &bridge.cfg, ts);
        const double edge_rpm = br_speed_rpm(&bridge.spd, &bridge.cfg, speed_capture_now());

#if BR_FW_PROFILE == BR_FW_ESC
        br_inputs in = {0, 0.0, 0.0, 0, 0.0, 0.0};
        in.rpm = edge_rpm;

        /* 2. INA226 shunt and bus voltage; a wrong manufacturer id counts as a failure (checked once a second) */
        uint16_t raw_shunt = 0, raw_bus = 0, id = 0;
        int ok = i2c_read_reg16(PIN_I2C_ADDR_INA226, INA226_REG_SHUNT, &raw_shunt) == 0 &&
                 i2c_read_reg16(PIN_I2C_ADDR_INA226, INA226_REG_BUS, &raw_bus) == 0;
        if (ok && ++ina_checks >= 100u) {
            ina_checks = 0;
            ina_id_bad = !(i2c_read_reg16(PIN_I2C_ADDR_INA226, INA226_REG_MANUF, &id) == 0 && id == INA226_MANUF_ID);
        }
        if (ina_id_bad) ok = 0;
        in.ina_ok = ok;
        if (ok) {
            in.i_dc_a = br_ina226_amps((int16_t)raw_shunt, bridge.cfg.shunt_ohm);
            in.u_bus_v = br_ina226_volts(raw_bus);
        } else {
            dbg_ina_errors++;
        }

        /* 3. DS18B20, advanced by one short step */
        uint8_t sp[9];
        if (ow_service(now, sp)) {
            if (br_ds18b20_parse(sp, &in.temp_c) == 0) in.temp_new = 1;
            else dbg_bad_crc++;
        }

        /* 4. the bridge tick, then the pulse: the only path to the ESC */
        br_bridge_tick(&bridge, now, &in);
        esc_pwm_set(bridge.pulse_ticks);
#else
        /* 2. the ADC sums of the last 10 ms (taken in the PWM interrupt), the bridge tick, then the pins: the only path to the driver */
        hal_adc_acc acc;
        dc_collect(&acc);
        const br_adc_raw raw = {acc.n_on, acc.sum_bus, acc.sum_cur, acc.n_off, acc.sum_emf, acc.faults,
                                acc.win_done, acc.win_n, acc.win_sum1, acc.win_sum2};
        if (acc.faults) dbg_ina_errors++;
        br_bridge_tick_dc(&bridge, now, &raw, edge_rpm);
        dc_set(bridge.dc.pwm_active, bridge.pwm_compare, bridge.dc.dir1, bridge.dc.dir2, bridge.dc.en, bridge.win_request);
#endif

        /* 5. one telemetry line per valid command */
        char line[BR_TLM_MAX];
        for (size_t n; (n = br_bridge_reply(&bridge, line, sizeof line)) > 0;)
            if (uart_write((const uint8_t *)line, n) == 0) bridge.reply_dropped++;

        /* 6. LED: slow when disarmed, quick when arming, on when running, fast when tripped */
        led_count++;
        switch (bridge.sup.state) {
            case BR_DISARMED: hal_led((led_count / 50u) & 1u); break;
            case BR_ARMING: hal_led((led_count / 12u) & 1u); break;
            case BR_RUNNING: hal_led(1); break;
            default: hal_led((led_count / 5u) & 1u); break;
        }

        /* 7. the iteration is complete and the output is inside its limits: tell both watchdogs */
        dbg_ticks++;
        const uint32_t us = (hal_cycles() - t0) / (HAL_CPU_HZ / 1000000u);
        if (us > dbg_max_tick_us) dbg_max_tick_us = us;
        if (bridge.sup.out >= 0.0 && bridge.sup.out <= bridge.cfg.duty_max) {
            out_heartbeat(hal_millis());
            hal_wdg_kick();
        }
    }
}

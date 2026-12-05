/* DS18B20 on a bit banged 1-Wire bus. One device only (ROM skipped). The conversion is a state machine
 * advanced by ow_service(), one short step per call, so the control loop never waits for the sensor:
 *   reset, skip ROM + convert T, (wait 800 ms with no bus traffic), reset, skip ROM + read scratchpad
 *   in three chunks. Slot timing is the standard speed table of the DS18B20 data sheet (checked against the DS18B20 data sheet, the real edges are not measured).
 * simplification: interrupts are masked for single bit slots (under 75 us), which delays the UART interrupt a little. */
#include "../pins.h"
#include "hal.h"

#define OW_CONVERT_MS 800u      /* 12 bit conversion takes up to 750 ms */
#define OW_RETRY_MS   200u      /* after a missing presence pulse */
#define OW_PERIOD_MS  250u      /* pause between two readings, adds to the conversion time */

static void low(void) { GPIO_BSRR(PIN_OW_PORT) = 1u << (PIN_OW_PIN + 16u); }
static void release(void) { GPIO_BSRR(PIN_OW_PORT) = 1u << PIN_OW_PIN; }
static int level(void) { return (GPIO_IDR(PIN_OW_PORT) >> PIN_OW_PIN) & 1u; }

void ow_init(void) {
    hal_gpio_config(PIN_OW_PORT, PIN_OW_PIN, GPIO_MODE_OUT, GPIO_PULL_UP, GPIO_OTYPE_OD, 0);   /* output, pull-up, open drain: high = released */
    release();
}

/* returns 1 when a device answered with a presence pulse */
static int ow_reset(void) {
    release();
    hal_delay_us(5);
    if (!level()) return 0;                 /* the line is held low: short or no pull-up */
    low();
    hal_delay_us(480);
    const uint32_t irq = hal_irq_disable();
    release();
    hal_delay_us(70);
    const int present = !level();           /* a device pulls the line low 15..60 us after the release */
    hal_irq_restore(irq);
    hal_delay_us(410);
    return present && level();
}

static void write_bit(int b) {
    const uint32_t irq = hal_irq_disable();
    low();
    if (b) {
        hal_delay_us(6);
        release();
        hal_delay_us(64);
    } else {
        hal_delay_us(60);
        release();
        hal_delay_us(10);
    }
    hal_irq_restore(irq);
}

static int read_bit(void) {
    const uint32_t irq = hal_irq_disable();
    low();
    hal_delay_us(2);
    release();
    hal_delay_us(8);
    const int v = level();
    hal_delay_us(55);
    hal_irq_restore(irq);
    return v;
}

static void write_byte(uint8_t v) {
    for (int i = 0; i < 8; i++) {
        write_bit(v & 1u);
        v >>= 1;
    }
}

static uint8_t read_byte(void) {
    uint8_t v = 0;
    for (int i = 0; i < 8; i++) v |= (uint8_t)(read_bit() << i);
    return v;
}

enum { S_IDLE, S_CONVERT, S_WAIT, S_RESET2, S_READ_CMD, S_READ_A, S_READ_B, S_READ_C };
static uint32_t state = S_IDLE, t_mark, failures;
static uint8_t pad[9];

uint32_t ow_failures(void) { return failures; }

int ow_service(uint32_t now_ms, uint8_t sp[9]) {
    switch (state) {
        case S_IDLE:
            if ((uint32_t)(now_ms - t_mark) < OW_PERIOD_MS) return 0;
            if (!ow_reset()) {
                failures++;
                t_mark = now_ms + OW_RETRY_MS - OW_PERIOD_MS;
                return 0;
            }
            state = S_CONVERT;
            return 0;
        case S_CONVERT:
            write_byte(0xCC);               /* skip ROM */
            write_byte(0x44);               /* convert T */
            t_mark = now_ms;
            state = S_WAIT;
            return 0;
        case S_WAIT:
            if ((uint32_t)(now_ms - t_mark) >= OW_CONVERT_MS) state = S_RESET2;
            return 0;
        case S_RESET2:
            if (!ow_reset()) {
                failures++;
                state = S_IDLE;
                t_mark = now_ms;
                return 0;
            }
            state = S_READ_CMD;
            return 0;
        case S_READ_CMD:
            write_byte(0xCC);
            write_byte(0xBE);               /* read scratchpad */
            state = S_READ_A;
            return 0;
        case S_READ_A:
            for (int i = 0; i < 3; i++) pad[i] = read_byte();
            state = S_READ_B;
            return 0;
        case S_READ_B:
            for (int i = 3; i < 6; i++) pad[i] = read_byte();
            state = S_READ_C;
            return 0;
        default:
            for (int i = 6; i < 9; i++) pad[i] = read_byte();
            for (int i = 0; i < 9; i++) sp[i] = pad[i];
            state = S_IDLE;
            t_mark = now_ms;
            return 1;
    }
}

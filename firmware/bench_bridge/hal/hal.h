/* Register level drivers of the bench bridge for the STM32F407, HSI 16 MHz, no PLL, no vendor HAL.
 * NONE OF THIS HAS RUN ON THE CHIP. It only compiles. Pins come from ../pins.h and nowhere else. */
#ifndef HAL_H
#define HAL_H

#include <stddef.h>
#include <stdint.h>

#include "regs.h"
#include "../core/bridge_core.h"

#define HAL_CPU_HZ        16000000u   /* HSI, and AHB = APB1 = APB2 = SYSCLK (no prescalers) */
#define ESC_TICKS_PER_US  16u         /* ESC timer counts at the 16 MHz timer clock: 1/16 us per tick */
#define ESC_PERIOD_US     20000u      /* 50 Hz */
#define ESC_SAFE_PULSE_US 1000u       /* throttle 0 before the configuration exists: equals the default pulse_min_us */
#define OUT_DEADMAN_MS    50u         /* the main loop must report in at least this often */

/* Cortex-M interrupt mask: returns the old state for hal_irq_restore. */
static inline uint32_t hal_irq_disable(void) {
    uint32_t p;
    __asm volatile("mrs %0, primask\n\tcpsid i" : "=r"(p)::"memory");
    return p;
}
static inline void hal_irq_restore(uint32_t p) { __asm volatile("msr primask, %0" ::"r"(p) : "memory"); }

/* Pin helpers, header only so they can run before .data and .bss exist. */
static inline void hal_gpio_clock(uint32_t port) { RCC_AHB1ENR |= 1u << port; (void)RCC_AHB1ENR; }
/* mode 0 input, 1 output, 2 alternate function, 3 analog; pull 0 none, 1 up, 2 down; od 1 = open drain */
static inline void hal_gpio_config(uint32_t port, uint32_t pin, uint32_t mode, uint32_t pull, uint32_t od, uint32_t af) {
    hal_gpio_clock(port);
    GPIO_OTYPER(port) = (GPIO_OTYPER(port) & ~(1u << pin)) | (od << pin);
    GPIO_OSPEEDR(port) = (GPIO_OSPEEDR(port) & ~(3u << (2u * pin))) | (GPIO_SPEED_FAST << (2u * pin));   /* 2 = fast */
    GPIO_PUPDR(port) = (GPIO_PUPDR(port) & ~(3u << (2u * pin))) | (pull << (2u * pin));
    if (pin < 8u) GPIO_AFRL(port) = (GPIO_AFRL(port) & ~(15u << (4u * pin))) | (af << (4u * pin));
    else GPIO_AFRH(port) = (GPIO_AFRH(port) & ~(15u << (4u * (pin - 8u)))) | (af << (4u * (pin - 8u)));
    GPIO_MODER(port) = (GPIO_MODER(port) & ~(3u << (2u * pin))) | (mode << (2u * pin));
}

/* ---- hal_core.c */
void hal_init(void);                  /* clock on HSI, cycle counter, SysTick 1 kHz, LED pin */
uint32_t hal_millis(void);            /* ms since start, wraps after 49 days */
uint32_t hal_cycles(void);            /* free running CPU cycle counter (16 MHz) */
void hal_delay_us(uint32_t us);       /* busy wait, for the 1-Wire slots only */
void hal_led(int on);
int hal_reset_was_watchdog(void);     /* reads and clears the reset flags */
void hal_wdg_start(void);             /* about 200 ms (LSI is 32 kHz nominal, 17..47 kHz: 136..376 ms) */
void hal_wdg_kick(void);              /* does nothing once the dead man switch has fired: the chip then resets */

/* ---- output stage, one of two files per profile: hal_pwm.c (ESC) or hal_dcmotor.c (DC motor) */
void out_safe_start(void);            /* first call of Reset_Handler. ESC: pulse of ESC_SAFE_PULSE_US. DC motor: all four output pins low. Needs no RAM */
void esc_pwm_set(uint32_t ticks);     /* ESC: pulse width in 1/16 us; ignored after the dead man switch fired */
void out_deadman_arm(uint32_t now_ms);
void out_heartbeat(uint32_t now_ms);  /* the main loop calls this once per iteration */
void out_deadman_tick(uint32_t now_ms); /* SysTick: forces the safe pulse when the heartbeat stopped */
int out_deadman_fired(void);
/* DC motor profile (hal_dcmotor.c). One PWM period is period_ticks of the 16 MHz timer. */
typedef struct {
    uint32_t n_on, sum_bus, sum_cur;      /* ADC samples taken in the on-time (current, then bus voltage) */
    uint32_t n_off, sum_emf;              /* BR_EMF_IN_PWM: samples of the motor terminal near the end of a PWM off-time */
    uint32_t faults;                      /* ADC time outs; stays 1 for good once the ADC has failed */
    uint32_t win_done, win_n, win_sum1, win_sum2;   /* BR_EMF_WINDOW: the result of a window that ended */
} hal_adc_acc;
/* PWM timer, ADC and the sampling interrupt. The interrupt follows the plan of br_sampler_event with the configuration *cfg (which must stay
 * valid). Outputs stay undriven. */
void dc_init(const br_config *cfg);
/* pwm_active 1: the PWM pin carries the PWM with compare value `compare`; 0: it is a plain output held low. dir1, dir2, en: levels.
 * window 1: start a back-EMF window (the interrupt writes compare 0 for its length, whatever `compare` says). pwm_active 0 cancels a pending window. */
void dc_set(int pwm_active, uint32_t compare, int dir1, int dir2, int en, int window);
void dc_collect(hal_adc_acc *out);        /* the sums of the last tick, cleared by the call */

/* ---- hal_capture.c: speed edges (both profiles) */
void speed_capture_init(void);
int speed_capture_pop(uint32_t *ts);  /* oldest edge timestamp, 1 when there was one */
uint32_t speed_capture_now(void);     /* the capture timer counter now */
uint32_t speed_capture_lost(void);    /* edges lost: ring full or timer overcapture */

/* ---- hal_uart.c */
void uart_init(void);
int uart_getc(void);                  /* a received byte, or -1 */
size_t uart_write(const uint8_t *p, size_t n);   /* all or nothing, never blocks: 0 when it does not fit */
uint32_t uart_rx_lost(void);          /* bytes lost to a full ring or a line error */

/* ---- hal_i2c.c */
void i2c_init(void);
/* Read a 16 bit register (MSB first) of a device. 0 on success, a negative code on failure.
 * Every wait is bounded, the bus is reset after a failure. */
int i2c_read_reg16(uint8_t addr7, uint8_t reg, uint16_t *value);

/* ---- hal_onewire.c: DS18B20 */
void ow_init(void);
/* Advances the conversion by at most one short step (under 2 ms). Returns 1 when a new 9 byte scratchpad
 * was copied to sp (the caller checks the CRC), else 0. */
int ow_service(uint32_t now_ms, uint8_t sp[9]);
uint32_t ow_failures(void);           /* resets with no presence pulse */

#endif

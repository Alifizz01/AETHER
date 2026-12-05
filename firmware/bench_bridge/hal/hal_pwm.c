/* ESC profile: servo pulse by a 32 bit timer in PWM mode, and the dead man switch.
 * The timer runs at the 16 MHz timer clock (APB1 prescaler 1, so the timer clock equals PCLK1). */
#include "../pins.h"
#include "hal.h"

#if BR_FW_PROFILE == BR_FW_ESC

#define ESC_CCR TIM_CCR(PIN_ESC_TIM, PIN_ESC_CH)

/* Output compare setup for channel ch (1..4): PWM mode 1 with preload, enabled. */
static void pwm_channel_enable(uint32_t base, uint32_t ch) {
    const uint32_t shift = ((ch - 1u) & 1u) * 8u;
    volatile uint32_t *ccmr = (ch <= 2u) ? &TIM_CCMR1(base) : &TIM_CCMR2(base);
    *ccmr = (*ccmr & ~(0xFFu << shift)) | ((TIM_CCMR_OCM_PWM1 | TIM_CCMR_OCPE) << shift);   /* OCxM = 110 PWM 1, OCxPE preload */
    TIM_CCER(base) |= TIM_CCER_CCE(ch);
}

void out_safe_start(void) {
    /* Registers only: this runs before .data and .bss are set up. Counter 0 to 319999 (20 ms), pulse 1000 us. */
    RCC_APB1ENR |= PIN_ESC_TIM_EN;
    (void)RCC_APB1ENR;
    TIM_PSC(PIN_ESC_TIM) = 0;
    TIM_ARR(PIN_ESC_TIM) = ESC_PERIOD_US * ESC_TICKS_PER_US - 1u;
    ESC_CCR = ESC_SAFE_PULSE_US * ESC_TICKS_PER_US;
    pwm_channel_enable(PIN_ESC_TIM, PIN_ESC_CH);
    TIM_EGR(PIN_ESC_TIM) = TIM_EGR_UG;          /* load the preloaded registers */
    TIM_CR1(PIN_ESC_TIM) = TIM_CR1_ARPE | TIM_CR1_CEN;
    hal_gpio_config(PIN_ESC_PORT, PIN_ESC_PIN, GPIO_MODE_AF, GPIO_PULL_NONE, GPIO_OTYPE_PP, PIN_ESC_AF);
}

/* ---- dead man switch: SysTick forces the safe pulse when the main loop stopped reporting */
static volatile uint32_t hb_ms, hb_on, fired;

void out_deadman_arm(uint32_t now_ms) {
    hb_ms = now_ms;
    hb_on = 1;
}
void out_heartbeat(uint32_t now_ms) { hb_ms = now_ms; }
int out_deadman_fired(void) { return fired != 0; }

void out_deadman_tick(uint32_t now_ms) {
    if (hb_on && !fired && (uint32_t)(now_ms - hb_ms) > OUT_DEADMAN_MS) {
        fired = 1;
        ESC_CCR = ESC_SAFE_PULSE_US * ESC_TICKS_PER_US;
        TIM_EGR(PIN_ESC_TIM) = TIM_EGR_UG;      /* take it over at once, not at the next period: also restarts the period */
    }
}

void esc_pwm_set(uint32_t ticks) {
    if (fired) return;
    ESC_CCR = ticks;
}

#endif

/* ESC servo pulse by a 32 bit timer in PWM mode, and the speed capture on another 32 bit timer.
 * Both timers run at the 16 MHz timer clock (APB1 prescaler 1, so the timer clock equals PCLK1). */
#include "../pins.h"
#include "hal.h"

#define ESC_CCR TIM_CCR(PIN_ESC_TIM, PIN_ESC_CH)

/* Output compare setup for channel ch (1..4): PWM mode 1 with preload, enabled. */
static void pwm_channel_enable(uint32_t base, uint32_t ch) {
    const uint32_t shift = ((ch - 1u) & 1u) * 8u;
    volatile uint32_t *ccmr = (ch <= 2u) ? &TIM_CCMR1(base) : &TIM_CCMR2(base);
    *ccmr = (*ccmr & ~(0xFFu << shift)) | ((6u << 4 | 1u << 3) << shift);   /* OCxM = 110 PWM 1, OCxPE preload */
    TIM_CCER(base) |= 1u << (4u * (ch - 1u));
}

void esc_pwm_safe_start(void) {
    /* Registers only: this runs before .data and .bss are set up. Counter 0 to 319999 (20 ms), pulse 1000 us. */
    RCC_APB1ENR |= PIN_ESC_TIM_EN;
    (void)RCC_APB1ENR;
    TIM_PSC(PIN_ESC_TIM) = 0;
    TIM_ARR(PIN_ESC_TIM) = ESC_PERIOD_US * ESC_TICKS_PER_US - 1u;
    ESC_CCR = ESC_SAFE_PULSE_US * ESC_TICKS_PER_US;
    pwm_channel_enable(PIN_ESC_TIM, PIN_ESC_CH);
    TIM_EGR(PIN_ESC_TIM) = 1u;                 /* UG: load the preloaded registers */
    TIM_CR1(PIN_ESC_TIM) = (1u << 7) | 1u;     /* ARPE, CEN */
    hal_gpio_config(PIN_ESC_PORT, PIN_ESC_PIN, 2, 0, 0, PIN_ESC_AF);
}

/* ---- dead man switch: SysTick forces the safe pulse when the main loop stopped reporting */
static volatile uint32_t hb_ms, hb_on, fired;

void esc_deadman_arm(uint32_t now_ms) {
    hb_ms = now_ms;
    hb_on = 1;
}
void esc_heartbeat(uint32_t now_ms) { hb_ms = now_ms; }
int esc_deadman_fired(void) { return fired != 0; }

void esc_deadman_tick(uint32_t now_ms) {
    if (hb_on && !fired && (uint32_t)(now_ms - hb_ms) > ESC_DEADMAN_MS) {
        fired = 1;
        ESC_CCR = ESC_SAFE_PULSE_US * ESC_TICKS_PER_US;
        TIM_EGR(PIN_ESC_TIM) = 1u;             /* take it over at once, not at the next period: also restarts the period */
    }
}

void esc_pwm_set(uint32_t ticks) {
    if (fired) return;
    ESC_CCR = ticks;
}

/* ---- speed capture */
#define CAP_RING 32u
static volatile uint32_t cap_buf[CAP_RING];
static volatile uint32_t cap_head, cap_tail, cap_lost;

void speed_capture_init(void) {
    const uint32_t b = PIN_SPEED_TIM, ch = PIN_SPEED_CH;
    RCC_APB1ENR |= PIN_SPEED_TIM_EN;
    (void)RCC_APB1ENR;
    hal_gpio_config(PIN_SPEED_PORT, PIN_SPEED_PIN, 2, 1, 0, PIN_SPEED_AF);   /* AF, pull-up */
    TIM_PSC(b) = 0;
    TIM_ARR(b) = 0xFFFFFFFFu;
    const uint32_t shift = ((ch - 1u) & 1u) * 8u;
    volatile uint32_t *ccmr = (ch <= 2u) ? &TIM_CCMR1(b) : &TIM_CCMR2(b);
    *ccmr = (*ccmr & ~(0xFFu << shift)) | (((PIN_SPEED_FILTER << 4) | 1u) << shift);   /* CCxS = 01 input on TIx, filter */
    TIM_CCER(b) = (TIM_CCER(b) & ~(0xFu << (4u * (ch - 1u)))) | (1u << (4u * (ch - 1u)));  /* CCxE, rising edge (CCxP = 0) */
    TIM_DIER(b) |= 1u << ch;                   /* CCxIE */
    TIM_EGR(b) = 1u;
    TIM_CR1(b) = 1u;                           /* CEN */
    NVIC_ISER(PIN_SPEED_IRQN) = 1u << (PIN_SPEED_IRQN % 32u);
}

void PIN_SPEED_ISR(void) {
    const uint32_t b = PIN_SPEED_TIM, ch = PIN_SPEED_CH;
    const uint32_t sr = TIM_SR(b);
    if (sr & (1u << (8u + ch))) {              /* CCxOF: an edge was missed */
        TIM_SR(b) = ~(1u << (8u + ch));
        cap_lost++;
    }
    if (sr & (1u << ch)) {                     /* CCxIF: reading CCRx clears it */
        const uint32_t ts = TIM_CCR(b, ch);
        const uint32_t next = (cap_head + 1u) % CAP_RING;
        if (next == cap_tail) {
            cap_lost++;
        } else {
            cap_buf[cap_head] = ts;
            cap_head = next;
        }
    }
}

int speed_capture_pop(uint32_t *ts) {
    if (cap_tail == cap_head) return 0;
    *ts = cap_buf[cap_tail];
    cap_tail = (cap_tail + 1u) % CAP_RING;
    return 1;
}

uint32_t speed_capture_now(void) { return TIM_CNT(PIN_SPEED_TIM); }
uint32_t speed_capture_lost(void) { return cap_lost; }

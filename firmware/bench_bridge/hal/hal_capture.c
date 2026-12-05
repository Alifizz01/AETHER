/* Speed capture: edge timestamps of one input pin by input capture on a 32 bit timer (both profiles).
 * The timer runs at the 16 MHz timer clock. */
#include "../pins.h"
#include "hal.h"

/* ---- speed capture */
#define CAP_RING 32u
static volatile uint32_t cap_buf[CAP_RING];
static volatile uint32_t cap_head, cap_tail, cap_lost;

void speed_capture_init(void) {
    const uint32_t b = PIN_SPEED_TIM, ch = PIN_SPEED_CH;
    RCC_APB1ENR |= PIN_SPEED_TIM_EN;
    (void)RCC_APB1ENR;
    hal_gpio_config(PIN_SPEED_PORT, PIN_SPEED_PIN, GPIO_MODE_AF, GPIO_PULL_UP, GPIO_OTYPE_PP, PIN_SPEED_AF);   /* AF, pull-up */
    TIM_PSC(b) = 0;
    TIM_ARR(b) = 0xFFFFFFFFu;
    const uint32_t shift = ((ch - 1u) & 1u) * 8u;
    volatile uint32_t *ccmr = (ch <= 2u) ? &TIM_CCMR1(b) : &TIM_CCMR2(b);
    *ccmr = (*ccmr & ~(0xFFu << shift)) | ((TIM_CCMR_ICF(PIN_SPEED_FILTER) | TIM_CCMR_CCS_TI) << shift);   /* CCxS = 01 input on TIx, filter */
    TIM_CCER(b) = (TIM_CCER(b) & ~TIM_CCER_FIELD(ch)) | TIM_CCER_CCE(ch);  /* CCxE, rising edge (CCxP = 0) */
    TIM_DIER(b) |= TIM_DIER_CCIE(ch);
    TIM_EGR(b) = TIM_EGR_UG;
    TIM_CR1(b) = TIM_CR1_CEN;
    NVIC_ISER(PIN_SPEED_IRQN) = 1u << (PIN_SPEED_IRQN % 32u);
}

void PIN_SPEED_ISR(void) {
    const uint32_t b = PIN_SPEED_TIM, ch = PIN_SPEED_CH;
    if (TIM_SR(b) & TIM_SR_CCIF(ch)) {         /* CCxIF: reading CCRx clears it */
        const uint32_t ts = TIM_CCR(b, ch);
        const uint32_t next = (cap_head + 1u) % CAP_RING;
        if (next == cap_tail) {
            cap_lost++;
        } else {
            cap_buf[cap_head] = ts;
            cap_head = next;
        }
    }
    /* RM0090 (input capture mode): read the data BEFORE the over-capture flag, so that an over-capture between
     * reading the flag and reading the data is not lost. CCxOF is cleared by writing 0 to it. */
    if (TIM_SR(b) & TIM_SR_CCOF(ch)) {
        TIM_SR(b) = ~TIM_SR_CCOF(ch);
        cap_lost++;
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

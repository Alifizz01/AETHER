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

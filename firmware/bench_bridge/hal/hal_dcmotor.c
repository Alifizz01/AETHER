/* DC motor profile: PWM duty cycle to a driver board, three static outputs, and the ADC samples tied to the PWM.
 *
 *   timer period (50 us at 20 kHz)
 *   |<-------- on-time ------->|<--------- off-time (driver coasts) --------->|
 *   update event: ADC current, then bus voltage           compare 1, near the end: ADC motor terminal (back-EMF)
 *
 * One interrupt of the PWM timer does both: the update event at the start of the period (the PWM pin goes high there when
 * the compare value is above 0) samples the current and the bus voltage, the compare-1 event shortly before the end of the
 * period samples the motor terminal. Only one period in DC_ADC_EVERY_N_PERIODS is sampled, to keep the CPU load low.
 * The core (br_bridge_tick_dc) decides from the duty whether the on-time and the off-time were long enough to trust them.
 *
 * NOT RUN ON THE CHIP. Register values marked "verify against RM0090" are from memory. */
#include "../pins.h"
#include "hal.h"

#if BR_FW_PROFILE == BR_FW_DCMOTOR

#define T       PIN_DC_PWM_TIM
#define CH      PIN_DC_PWM_CH
#define CCR     TIM_CCR(T, CH)
#define SR_UIF   (1u << 0)
#define SR_CC1IF (1u << 1)
#define CR2_ADON    (1u << 0)
#define CR2_SWSTART (1u << 30)
#define ADC_SR_EOC  (1u << 1)

static void pin_level(uint32_t port, uint32_t pin, int level) {
    GPIO_BSRR(port) = level ? (1u << pin) : (1u << (pin + 16u));
}
static void pin_mode(uint32_t port, uint32_t pin, uint32_t mode) {
    GPIO_MODER(port) = (GPIO_MODER(port) & ~(3u << (2u * pin))) | (mode << (2u * pin));
}

/* All four output pins low and plain outputs: the motor is undriven in every driver family. */
static void all_undriven(void) {
    pin_level(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 0);
    pin_mode(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 1);
    pin_level(PIN_DC_DIR1_PORT, PIN_DC_DIR1_PIN, 0);
    pin_level(PIN_DC_DIR2_PORT, PIN_DC_DIR2_PIN, 0);
    pin_level(PIN_DC_EN_PORT, PIN_DC_EN_PIN, 0);
}

void out_safe_start(void) {
    /* Registers only: this runs before .data and .bss are set up. The output data registers reset to 0, so each pin
     * goes low in the same write that makes it an output. */
    hal_gpio_config(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 1, 0, 0, 0);
    hal_gpio_config(PIN_DC_DIR1_PORT, PIN_DC_DIR1_PIN, 1, 0, 0, 0);
    hal_gpio_config(PIN_DC_DIR2_PORT, PIN_DC_DIR2_PIN, 1, 0, 0, 0);
    hal_gpio_config(PIN_DC_EN_PORT, PIN_DC_EN_PIN, 1, 0, 0, 0);
    all_undriven();
}

/* ---- dead man switch: SysTick undrives the motor when the main loop has not reported in for OUT_DEADMAN_MS */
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
        all_undriven();
    }
}

/* ---- ADC sampling */
static volatile uint32_t acc_n_on, acc_sum_bus, acc_sum_cur, acc_n_off, acc_sum_emf, acc_faults, adc_dead;
static volatile uint32_t period_count, sampling;

static void adc_set_sample_time(uint32_t ch, uint32_t code) {
    if (ch < 10u) ADC_SMPR2 = (ADC_SMPR2 & ~(7u << (3u * ch))) | (code << (3u * ch));
    else ADC_SMPR1 = (ADC_SMPR1 & ~(7u << (3u * (ch - 10u)))) | (code << (3u * (ch - 10u)));
}

/* one software triggered conversion of one channel, bounded wait: 0 ok, -1 time out */
static int adc_convert(uint32_t ch, uint32_t *v) {
    ADC_SQR3 = ch;
    ADC_SR = 0;
    ADC_CR2 = CR2_ADON | CR2_SWSTART;
    for (uint32_t n = DC_ADC_SPIN; n; n--) {
        if (ADC_SR & ADC_SR_EOC) {
            *v = ADC_DR & 0xFFFu;
            return 0;
        }
    }
    return -1;
}

static void adc_failed(void) {
    acc_faults++;
    adc_dead = 1;
    TIM_DIER(T) &= ~(SR_UIF | SR_CC1IF);   /* stop sampling for good: the bridge sees no samples and trips (power sensor) */
}

void PIN_DC_ISR(void) {
    const uint32_t sr = TIM_SR(T);
    if (sr & SR_UIF) {
        TIM_SR(T) = ~SR_UIF;
        if (++period_count >= DC_ADC_EVERY_N_PERIODS) {
            period_count = 0;
            sampling = 1;
            uint32_t cur, bus;
            if (adc_convert(PIN_ADC_CUR_CH, &cur) != 0 || adc_convert(PIN_ADC_BUS_CH, &bus) != 0) {
                adc_failed();
                return;
            }
            acc_sum_cur += cur;
            acc_sum_bus += bus;
            acc_n_on++;
        } else {
            sampling = 0;
        }
    }
    if (sr & SR_CC1IF) {
        TIM_SR(T) = ~SR_CC1IF;
        if (sampling) {
            sampling = 0;
            uint32_t emf;
            if (adc_convert(PIN_ADC_EMF_CH, &emf) != 0) {
                adc_failed();
                return;
            }
            acc_sum_emf += emf;
            acc_n_off++;
        }
    }
}

void dc_init(uint32_t period_ticks) {
    /* ADC: analog pins, clock, sample times, one conversion per start */
    hal_gpio_config(PIN_ADC_BUS_PORT, PIN_ADC_BUS_PIN, 3, 0, 0, 0);
    hal_gpio_config(PIN_ADC_CUR_PORT, PIN_ADC_CUR_PIN, 3, 0, 0, 0);
    hal_gpio_config(PIN_ADC_EMF_PORT, PIN_ADC_EMF_PIN, 3, 0, 0, 0);
    RCC_APB2ENR |= APB2EN_ADC1;
    (void)RCC_APB2ENR;
    ADC_CCR &= ~(3u << 16);                          /* ADCPRE = 00: ADC clock = PCLK2 / 2 = 8 MHz */
    adc_set_sample_time(PIN_ADC_CUR_CH, DC_ADC_SMP_ON);
    adc_set_sample_time(PIN_ADC_BUS_CH, DC_ADC_SMP_ON);
    adc_set_sample_time(PIN_ADC_EMF_CH, DC_ADC_SMP_EMF);
    ADC_SQR1 = 0;                                    /* one conversion */
    ADC_CR2 = CR2_ADON;
    hal_delay_us(20);                                /* ADC power-up time */

    /* PWM timer: PWM mode 1 with preload on the PWM channel, channel 1 is the off-time sample point (no output) */
    RCC_APB1ENR |= PIN_DC_PWM_TIM_EN;
    (void)RCC_APB1ENR;
    TIM_PSC(T) = 0;
    TIM_ARR(T) = period_ticks - 1u;
    CCR = 0;
    TIM_CCR(T, 1) = (period_ticks > DC_EMF_LEAD_TICKS) ? period_ticks - DC_EMF_LEAD_TICKS : period_ticks / 2u;
    {
        const uint32_t shift = ((CH - 1u) & 1u) * 8u;
        volatile uint32_t *ccmr = (CH <= 2u) ? &TIM_CCMR1(T) : &TIM_CCMR2(T);
        *ccmr = (*ccmr & ~(0xFFu << shift)) | ((6u << 4 | 1u << 3) << shift);   /* OCxM = 110 PWM 1, OCxPE preload */
    }
    TIM_CCER(T) |= 1u << (4u * (CH - 1u));
    TIM_EGR(T) = 1u;                                 /* UG: load the preloaded registers */
    TIM_SR(T) = 0;
    TIM_DIER(T) = SR_UIF | SR_CC1IF;
    TIM_CR1(T) = (1u << 7) | 1u;                     /* ARPE, CEN */
    NVIC_ISER(PIN_DC_IRQN) = 1u << (PIN_DC_IRQN % 32u);
}

void dc_set(int pwm_active, uint32_t compare, int dir1, int dir2, int en) {
    if (fired) return;
    if (pwm_active) {
        /* direction and enable first, then the PWM pin, so the driver never sees a PWM with the wrong direction */
        pin_level(PIN_DC_DIR1_PORT, PIN_DC_DIR1_PIN, dir1);
        pin_level(PIN_DC_DIR2_PORT, PIN_DC_DIR2_PIN, dir2);
        pin_level(PIN_DC_EN_PORT, PIN_DC_EN_PIN, en);
        CCR = compare;
        hal_gpio_config(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 2, 0, 0, PIN_DC_PWM_AF);
    } else {
        /* the PWM pin first (low, plain output), then the rest levels */
        pin_level(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 0);
        pin_mode(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 1);
        CCR = 0;
        pin_level(PIN_DC_DIR1_PORT, PIN_DC_DIR1_PIN, dir1);
        pin_level(PIN_DC_DIR2_PORT, PIN_DC_DIR2_PIN, dir2);
        pin_level(PIN_DC_EN_PORT, PIN_DC_EN_PIN, en);
    }
}

void dc_collect(hal_adc_acc *out) {
    const uint32_t irq = hal_irq_disable();
    out->n_on = acc_n_on;
    out->sum_bus = acc_sum_bus;
    out->sum_cur = acc_sum_cur;
    out->n_off = acc_n_off;
    out->sum_emf = acc_sum_emf;
    out->faults = acc_faults + (adc_dead ? 1u : 0u);
    acc_n_on = acc_sum_bus = acc_sum_cur = acc_n_off = acc_sum_emf = acc_faults = 0;
    hal_irq_restore(irq);
}

#endif

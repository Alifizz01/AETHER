/* DC motor profile: PWM duty cycle to a driver board, three static outputs, and the ADC samples tied to the PWM.
 *
 *   timer period (50 us at 20 kHz)
 *   |<-------- on-time ------->|<--------- off-time (driver coasts) --------->|
 *   update event: ADC current, then bus voltage
 *
 * One interrupt of the PWM timer (TIM5) per PWM period does everything, following the plan of br_sampler_event (core/conv.c, tested
 * on the PC against a simulated motor):
 *   - most periods: nothing, one in on_sample_div: current and bus voltage right after the pin went high (the on-time),
 *   - BR_EMF_WINDOW: when the core asks for a window the interrupt writes compare 0 for the length of the window (the output is off,
 *     the driver coasts) and samples the motor terminal twice, at half and at the end of the window. No on-time sample is taken in
 *     any period of the window, so the window cannot pull the current average down.
 *   - BR_EMF_IN_PWM (alternative): a sample of the terminal near the end of a PWM off-time, at the compare-1 event.
 * The core (br_bridge_tick_dc) decides from the numbers whether they are valid.
 *
 * NOT RUN ON THE CHIP. The register offsets and bit names are checked against ST's SVD by verify/check_hw_facts.py; the timing is not. */
#include "../pins.h"
#include "hal.h"

#if BR_FW_PROFILE == BR_FW_DCMOTOR

#define T       PIN_DC_PWM_TIM
#define CH      PIN_DC_PWM_CH
#define CCR     TIM_CCR(T, CH)

static void pin_level(uint32_t port, uint32_t pin, int level) {
    GPIO_BSRR(port) = level ? (1u << pin) : (1u << (pin + 16u));
}
static void pin_mode(uint32_t port, uint32_t pin, uint32_t mode) {
    GPIO_MODER(port) = (GPIO_MODER(port) & ~(3u << (2u * pin))) | (mode << (2u * pin));
}

/* All four output pins low and plain outputs: the motor is undriven in every driver family. */
static void all_undriven(void) {
    pin_level(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 0);
    pin_mode(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, GPIO_MODE_OUT);
    pin_level(PIN_DC_DIR1_PORT, PIN_DC_DIR1_PIN, 0);
    pin_level(PIN_DC_DIR2_PORT, PIN_DC_DIR2_PIN, 0);
    pin_level(PIN_DC_EN_PORT, PIN_DC_EN_PIN, 0);
}

void out_safe_start(void) {
    /* Registers only: this runs before .data and .bss are set up. The output data registers reset to 0, so each pin
     * goes low in the same write that makes it an output. */
    hal_gpio_config(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, GPIO_MODE_OUT, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
    hal_gpio_config(PIN_DC_DIR1_PORT, PIN_DC_DIR1_PIN, GPIO_MODE_OUT, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
    hal_gpio_config(PIN_DC_DIR2_PORT, PIN_DC_DIR2_PIN, GPIO_MODE_OUT, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
    hal_gpio_config(PIN_DC_EN_PORT, PIN_DC_EN_PIN, GPIO_MODE_OUT, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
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
static const br_config *g_cfg;
static br_sampler smp;
static volatile uint32_t target_compare, win_request;
static volatile uint32_t acc_n_on, acc_sum_bus, acc_sum_cur, acc_n_off, acc_sum_emf, acc_faults, adc_dead;
static volatile uint32_t acc_win_done, acc_win_sum1, acc_win_sum2;
static uint32_t win_first_sum;

static void adc_set_sample_time(uint32_t ch, uint32_t code) {
    if (ch < 10u) ADC_SMPR2 = (ADC_SMPR2 & ~(7u << (3u * ch))) | (code << (3u * ch));
    else ADC_SMPR1 = (ADC_SMPR1 & ~(7u << (3u * (ch - 10u)))) | (code << (3u * (ch - 10u)));
}

/* one software triggered conversion of one channel, bounded wait: 0 ok, -1 time out */
static int adc_convert(uint32_t ch, uint32_t *v) {
    ADC_SQR3 = ch;
    ADC_SR = 0;
    ADC_CR2 = ADC_CR2_ADON | ADC_CR2_SWSTART;
    for (uint32_t n = DC_ADC_SPIN; n; n--) {
        if (ADC_SR & ADC_SR_EOC) {
            *v = ADC_DR & 0xFFFu;
            return 0;
        }
    }
    return -1;
}

static int adc_sum(uint32_t ch, uint32_t n, uint32_t *sum) {
    uint32_t acc = 0, v;
    for (uint32_t k = 0; k < n; k++) {
        if (adc_convert(ch, &v) != 0) return -1;
        acc += v;
    }
    *sum = acc;
    return 0;
}

static void adc_failed(void) {
    acc_faults++;
    adc_dead = 1;
    TIM_DIER(T) &= ~(TIM_DIER_UIE | TIM_DIER_CCIE(1));   /* stop sampling for good: the bridge sees no samples and trips (power sensor) */
}

void PIN_DC_ISR(void) {
    const uint32_t sr = TIM_SR(T);
    if (sr & TIM_SR_UIF) {
        TIM_SR(T) = ~TIM_SR_UIF;
        int started = 0;
        const br_plan p = br_sampler_event(&smp, g_cfg, win_request != 0, &started);
        if (started) win_request = 0;
        CCR = p.output_off ? 0u : target_compare;
        if (p.sample_on) {
            uint32_t cur, bus;
            if (adc_convert(PIN_ADC_CUR_CH, &cur) != 0 || adc_convert(PIN_ADC_BUS_CH, &bus) != 0) {
                adc_failed();
                return;
            }
            acc_sum_cur += cur;
            acc_sum_bus += bus;
            acc_n_on++;
        }
        if (p.sample_win) {
            uint32_t sum;
            if (adc_sum(PIN_ADC_EMF_CH, DC_WIN_AVG, &sum) != 0) {
                adc_failed();
                return;
            }
            if (p.sample_win == 1) {
                win_first_sum = sum;
            } else {
                acc_win_sum1 = win_first_sum;
                acc_win_sum2 = sum;
                acc_win_done = 1;
            }
        }
    }
    if (sr & TIM_SR_CCIF(1)) {
        TIM_SR(T) = ~TIM_SR_CCIF(1);
        if (br_sampler_cc1(&smp)) {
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

void dc_init(const br_config *cfg) {
    const uint32_t period_ticks = br_pwm_period_ticks(cfg);
    g_cfg = cfg;
    br_sampler_init(&smp);
    /* ADC: analog pins, clock, sample times, one conversion per start */
    hal_gpio_config(PIN_ADC_BUS_PORT, PIN_ADC_BUS_PIN, GPIO_MODE_ANALOG, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
    hal_gpio_config(PIN_ADC_CUR_PORT, PIN_ADC_CUR_PIN, GPIO_MODE_ANALOG, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
    hal_gpio_config(PIN_ADC_EMF_PORT, PIN_ADC_EMF_PIN, GPIO_MODE_ANALOG, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
    RCC_APB2ENR |= APB2EN_ADC1;
    (void)RCC_APB2ENR;
    ADC_CCR &= ~ADC_CCR_ADCPRE_MASK;                 /* ADCPRE = 00: ADC clock = PCLK2 / 2 = 8 MHz */
    adc_set_sample_time(PIN_ADC_CUR_CH, DC_ADC_SMP_ON);
    adc_set_sample_time(PIN_ADC_BUS_CH, DC_ADC_SMP_ON);
    adc_set_sample_time(PIN_ADC_EMF_CH, DC_ADC_SMP_EMF);
    ADC_SQR1 = 0;                                    /* one conversion */
    ADC_CR2 = ADC_CR2_ADON;
    hal_delay_us(20);                                /* ADC power-up time: 3 us in the data sheet (tSTAB) */

    /* PWM timer: PWM mode 1 with preload on the PWM channel. Channel 1 (no output) is the off-time sample point of BR_EMF_IN_PWM. */
    RCC_APB1ENR |= PIN_DC_PWM_TIM_EN;
    (void)RCC_APB1ENR;
    TIM_PSC(T) = 0;
    TIM_ARR(T) = period_ticks - 1u;
    CCR = 0;
    TIM_CCR(T, 1) = (period_ticks > DC_EMF_LEAD_TICKS) ? period_ticks - DC_EMF_LEAD_TICKS : period_ticks / 2u;
    {
        const uint32_t shift = ((CH - 1u) & 1u) * 8u;
        volatile uint32_t *ccmr = (CH <= 2u) ? &TIM_CCMR1(T) : &TIM_CCMR2(T);
        *ccmr = (*ccmr & ~(0xFFu << shift)) | ((TIM_CCMR_OCM_PWM1 | TIM_CCMR_OCPE) << shift);   /* OCxM = 110 PWM 1, OCxPE preload */
    }
    TIM_CCER(T) |= TIM_CCER_CCE(CH);
    TIM_EGR(T) = TIM_EGR_UG;                         /* load the preloaded registers */
    TIM_SR(T) = 0;
    TIM_DIER(T) = TIM_DIER_UIE | (cfg->emf_method == BR_EMF_IN_PWM ? TIM_DIER_CCIE(1) : 0u);
    TIM_CR1(T) = TIM_CR1_ARPE | TIM_CR1_CEN;
    NVIC_ISER(PIN_DC_IRQN) = 1u << (PIN_DC_IRQN % 32u);
}

void dc_set(int pwm_active, uint32_t compare, int dir1, int dir2, int en, int window) {
    if (fired) return;
    if (pwm_active) {
        /* direction and enable first, then the PWM pin, so the driver never sees a PWM with the wrong direction */
        pin_level(PIN_DC_DIR1_PORT, PIN_DC_DIR1_PIN, dir1);
        pin_level(PIN_DC_DIR2_PORT, PIN_DC_DIR2_PIN, dir2);
        pin_level(PIN_DC_EN_PORT, PIN_DC_EN_PIN, en);
        target_compare = compare;
        if (window) win_request = 1;
        hal_gpio_config(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, GPIO_MODE_AF, GPIO_PULL_NONE, GPIO_OTYPE_PP, PIN_DC_PWM_AF);
    } else {
        /* the PWM pin first (low, plain output), then the rest levels. No window while undriven. */
        win_request = 0;
        target_compare = 0;
        pin_level(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, 0);
        pin_mode(PIN_DC_PWM_PORT, PIN_DC_PWM_PIN, GPIO_MODE_OUT);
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
    out->win_done = acc_win_done;
    out->win_n = DC_WIN_AVG;
    out->win_sum1 = acc_win_sum1;
    out->win_sum2 = acc_win_sum2;
    acc_n_on = acc_sum_bus = acc_sum_cur = acc_n_off = acc_sum_emf = acc_faults = 0;
    acc_win_done = acc_win_sum1 = acc_win_sum2 = 0;
    hal_irq_restore(irq);
}

#endif

/* Clock, SysTick, cycle counter, LED and watchdog. */
#include "../pins.h"
#include "hal.h"

static volatile uint32_t g_ms;

void SysTick_Handler(void) {
    g_ms++;
    out_deadman_tick(g_ms);
}

uint32_t hal_millis(void) { return g_ms; }
uint32_t hal_cycles(void) { return DWT_CYCCNT; }

void hal_delay_us(uint32_t us) {
    const uint32_t start = DWT_CYCCNT;
    const uint32_t n = us * (HAL_CPU_HZ / 1000000u);
    while ((uint32_t)(DWT_CYCCNT - start) < n) {
    }
}

void hal_init(void) {
    /* The reset state already is HSI 16 MHz with no prescalers. Make sure, in case a debugger left something on. */
    RCC_CR |= RCC_CR_HSION;
    for (uint32_t n = 100000; n && !(RCC_CR & RCC_CR_HSIRDY); n--) {
    }
    RCC_CFGR = 0;                                   /* SW = HSI, all prescalers 1 */
    for (uint32_t n = 100000; n && (RCC_CFGR & RCC_CFGR_SWS_MASK); n--) {
    }
    DEMCR |= CORE_DEMCR_TRCENA;
    DWT_CYCCNT = 0;
    DWT_CTRL |= CORE_DWT_CYCCNTENA;
    SYST_RVR = HAL_CPU_HZ / 1000u - 1u;
    SYST_CVR = 0;
    SYST_CSR = CORE_SYST_CLKSOURCE | CORE_SYST_TICKINT | CORE_SYST_ENABLE;
    hal_gpio_config(PIN_LED_PORT, PIN_LED_PIN, GPIO_MODE_OUT, GPIO_PULL_NONE, GPIO_OTYPE_PP, 0);
    hal_led(0);
}

void hal_led(int on) {
    const int level = PIN_LED_ACTIVE_HIGH ? on : !on;
    GPIO_BSRR(PIN_LED_PORT) = level ? (1u << PIN_LED_PIN) : (1u << (PIN_LED_PIN + 16u));
}

int hal_reset_was_watchdog(void) {
    const int w = (RCC_CSR & RCC_CSR_IWDGRSTF) != 0;
    RCC_CSR |= RCC_CSR_RMVF;
    return w;
}

void hal_wdg_start(void) {
    DBGMCU_APB1_FZ |= DBGMCU_APB1_FZ_IWDG_STOP;   /* freeze the watchdog while the debugger halts the core (RM0090 38.16.4: reset by POR only) */
    IWDG_KR = IWDG_KEY_START;          /* start (the LSI oscillator starts with it) */
    IWDG_KR = IWDG_KEY_ACCESS;         /* unlock PR and RLR */
    IWDG_PR = IWDG_PR_DIV32;           /* divide by 32: 1 kHz from a 32 kHz LSI */
    IWDG_RLR = 200;                   /* 200 counts: about 200 ms */
    for (uint32_t n = 100000; n && (IWDG_SR & (IWDG_SR_PVU | IWDG_SR_RVU)); n--) {
    }
    IWDG_KR = IWDG_KEY_RELOAD;
}

void hal_wdg_kick(void) {
    if (!out_deadman_fired()) IWDG_KR = IWDG_KEY_RELOAD;
}

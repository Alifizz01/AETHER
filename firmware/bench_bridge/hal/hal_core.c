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
    RCC_CR |= 1u;                                   /* HSION */
    for (uint32_t n = 100000; n && !(RCC_CR & 2u); n--) {
    }
    RCC_CFGR = 0;                                   /* SW = HSI, all prescalers 1 */
    for (uint32_t n = 100000; n && (RCC_CFGR & 0xCu); n--) {
    }
    DEMCR |= 1u << 24;                              /* TRCENA */
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;                                 /* CYCCNTENA */
    SYST_RVR = HAL_CPU_HZ / 1000u - 1u;
    SYST_CVR = 0;
    SYST_CSR = 7;                                   /* processor clock, interrupt, enable */
    hal_gpio_config(PIN_LED_PORT, PIN_LED_PIN, 1, 0, 0, 0);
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
    DBGMCU_APB1_FZ |= 1u << 12;       /* verify against RM0090: freeze the watchdog while the debugger halts the core */
    IWDG_KR = 0xCCCC;                 /* start (the LSI oscillator starts with it) */
    IWDG_KR = 0x5555;                 /* unlock PR and RLR */
    IWDG_PR = 3;                      /* divide by 32: 1 kHz from a 32 kHz LSI */
    IWDG_RLR = 200;                   /* 200 counts: about 200 ms */
    for (uint32_t n = 100000; n && (IWDG_SR & 3u); n--) {
    }
    IWDG_KR = 0xAAAA;
}

void hal_wdg_kick(void) {
    if (!out_deadman_fired()) IWDG_KR = 0xAAAA;
}

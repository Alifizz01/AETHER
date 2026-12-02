/* Reset handler and vector table of the bench bridge, STM32F407, HSI 16 MHz. Style of the Takt startup.c.
 * The first thing after reset is the output stage at its safe state (ESC: throttle 0 pulse; DC motor: all four pins low,
 * motor undriven); then RAM is set up; then main.
 * Peripheral interrupt handlers are named in pins.h next to their pins; every other interrupt is a stray one. */
#include <stdint.h>

#include "hal/hal.h"
#include "pins.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);
void SysTick_Handler(void);
void PIN_SPEED_ISR(void);
void PIN_UART_ISR(void);
#if BR_FW_PROFILE == BR_FW_DCMOTOR
void PIN_DC_ISR(void);
#endif

void Reset_Handler(void) {
    out_safe_start();       /* before anything else: the motor must be undriven, also after a watchdog reset */
    for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    main();
    for (;;) {
    }
}

/* A fault or a stray interrupt: stop here. The watchdog (if running) resets the chip, the dead man switch
 * has already forced the safe output, and a reset restarts the output stage in its safe state. */
static void Fault(void) {
    for (;;) {
    }
}

#define N_VECTORS (16u + IRQ_COUNT)

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
__attribute__((section(".isr_vector"), used)) void (*const vectors[N_VECTORS])(void) = {
    [0 ... N_VECTORS - 1] = Fault,
    [0] = (void (*)(void)) & _estack,
    [1] = Reset_Handler,
    [7 ... 10] = 0,
    [13] = 0,
    [15] = SysTick_Handler,
    [16u + PIN_SPEED_IRQN] = PIN_SPEED_ISR,
    [16u + PIN_UART_IRQN] = PIN_UART_ISR,
#if BR_FW_PROFILE == BR_FW_DCMOTOR
    [16u + PIN_DC_IRQN] = PIN_DC_ISR,
#endif
};
#pragma GCC diagnostic pop

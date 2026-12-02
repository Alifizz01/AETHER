/* I2C1 master, polling, 100 kHz, every wait bounded by a time out so a missing sensor never hangs the loop.
 * simplification: no bus clear for a slave that holds SDA low; the bus is reset by SWRST and the next tick tries again. */
#include "../pins.h"
#include "hal.h"

#define CR1_PE    (1u << 0)
#define CR1_START (1u << 8)
#define CR1_STOP  (1u << 9)
#define CR1_ACK   (1u << 10)
#define CR1_POS   (1u << 11)
#define CR1_SWRST (1u << 15)
#define SR1_SB    (1u << 0)
#define SR1_ADDR  (1u << 1)
#define SR1_BTF   (1u << 2)
#define SR1_RXNE  (1u << 6)
#define SR1_TXE   (1u << 7)
#define SR1_ERR   ((1u << 8) | (1u << 9) | (1u << 10) | (1u << 11) | (1u << 14))   /* BERR ARLO AF OVR TIMEOUT */
#define SR2_BUSY  (1u << 1)
#define I2C_TIMEOUT_US 1000u    /* per wait */

#define B PIN_I2C_BASE

static void bus_init(void) {
    I2C_CR1(B) = CR1_SWRST;
    I2C_CR1(B) = 0;
    I2C_CR2(B) = HAL_CPU_HZ / 1000000u;                 /* FREQ = 16 (MHz of PCLK1) */
    I2C_CCR(B) = HAL_CPU_HZ / (2u * 100000u);           /* standard mode 100 kHz: 16 MHz / (2 * 100 kHz) = 80 */
    I2C_TRISE(B) = HAL_CPU_HZ / 1000000u + 1u;          /* 1000 ns max rise time in standard mode: FREQ + 1 */
    I2C_CR1(B) = CR1_PE | CR1_ACK;
}

void i2c_init(void) {
    RCC_APB1ENR |= PIN_I2C_EN;
    (void)RCC_APB1ENR;
    hal_gpio_config(PIN_I2C_SCL_PORT, PIN_I2C_SCL_PIN, 2, 1, 1, PIN_I2C_SCL_AF);   /* AF, open drain, pull-up */
    hal_gpio_config(PIN_I2C_SDA_PORT, PIN_I2C_SDA_PIN, 2, 1, 1, PIN_I2C_SDA_AF);
    bus_init();
}

/* wait until a SR1 flag is set. 0 ok, -1 bus error flag, -2 time out */
static int wait_sr1(uint32_t flag) {
    const uint32_t t0 = hal_cycles();
    const uint32_t limit = I2C_TIMEOUT_US * (HAL_CPU_HZ / 1000000u);
    for (;;) {
        const uint32_t sr1 = I2C_SR1(B);
        if (sr1 & flag) return 0;
        if (sr1 & SR1_ERR) return -1;
        if ((uint32_t)(hal_cycles() - t0) > limit) return -2;
    }
}

static int wait_not_busy(void) {
    const uint32_t t0 = hal_cycles();
    const uint32_t limit = I2C_TIMEOUT_US * (HAL_CPU_HZ / 1000000u);
    while (I2C_SR2(B) & SR2_BUSY)
        if ((uint32_t)(hal_cycles() - t0) > limit) return -2;
    return 0;
}

static int transfer(uint8_t addr7, uint8_t reg, uint16_t *value) {
    int rc;
    if ((rc = wait_not_busy()) != 0) return rc;
    I2C_CR1(B) = (I2C_CR1(B) & ~CR1_POS) | CR1_ACK;
    /* write the register pointer */
    I2C_CR1(B) |= CR1_START;
    if ((rc = wait_sr1(SR1_SB)) != 0) return rc;
    I2C_DR(B) = (uint32_t)addr7 << 1;                    /* address + write; writing DR after reading SR1 clears SB */
    if ((rc = wait_sr1(SR1_ADDR)) != 0) return rc;
    (void)I2C_SR1(B);
    (void)I2C_SR2(B);                                    /* reading SR1 then SR2 clears ADDR */
    if ((rc = wait_sr1(SR1_TXE)) != 0) return rc;
    I2C_DR(B) = reg;
    if ((rc = wait_sr1(SR1_BTF)) != 0) return rc;
    /* repeated start, read two bytes (RM0090 master receiver, N = 2: POS and ACK set before ADDR, ACK cleared after it) */
    I2C_CR1(B) |= CR1_START;
    if ((rc = wait_sr1(SR1_SB)) != 0) return rc;
    I2C_DR(B) = ((uint32_t)addr7 << 1) | 1u;
    I2C_CR1(B) |= CR1_ACK | CR1_POS;
    if ((rc = wait_sr1(SR1_ADDR)) != 0) return rc;
    const uint32_t irq = hal_irq_disable();
    (void)I2C_SR1(B);
    (void)I2C_SR2(B);
    I2C_CR1(B) &= ~CR1_ACK;
    hal_irq_restore(irq);
    if ((rc = wait_sr1(SR1_BTF)) != 0) return rc;
    I2C_CR1(B) |= CR1_STOP;
    const uint32_t hi = I2C_DR(B);
    const uint32_t lo = I2C_DR(B);
    *value = (uint16_t)((hi << 8) | (lo & 0xFFu));
    return 0;
}

int i2c_read_reg16(uint8_t addr7, uint8_t reg, uint16_t *value) {
    const int rc = transfer(addr7, reg, value);
    if (rc != 0) {
        I2C_CR1(B) |= CR1_STOP;
        bus_init();                                      /* clears every error flag and a half finished transfer */
    }
    return rc;
}

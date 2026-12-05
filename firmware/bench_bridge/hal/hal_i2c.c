/* I2C1 master, polling, 100 kHz, every wait bounded by a time out so a missing sensor never hangs the loop.
 * simplification: no bus clear for a slave that holds SDA low; the bus is reset by SWRST and the next tick tries again. */
#include "../pins.h"
#include "hal.h"

#define SR1_ERR_MASK (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR | I2C_SR1_TIMEOUT)
#define I2C_TIMEOUT_US 1000u    /* per wait */

#define B PIN_I2C_BASE

static void bus_init(void) {
    I2C_CR1(B) = I2C_CR1_SWRST;
    I2C_CR1(B) = 0;
    I2C_CR2(B) = HAL_CPU_HZ / 1000000u;                 /* FREQ = 16 (MHz of PCLK1) */
    I2C_CCR(B) = HAL_CPU_HZ / (2u * 100000u);           /* standard mode 100 kHz: 16 MHz / (2 * 100 kHz) = 80 */
    I2C_TRISE(B) = HAL_CPU_HZ / 1000000u + 1u;          /* 1000 ns max rise time in standard mode: FREQ + 1 */
    I2C_CR1(B) = I2C_CR1_PE | I2C_CR1_ACK;
}

void i2c_init(void) {
    RCC_APB1ENR |= PIN_I2C_EN;
    (void)RCC_APB1ENR;
    hal_gpio_config(PIN_I2C_SCL_PORT, PIN_I2C_SCL_PIN, GPIO_MODE_AF, GPIO_PULL_UP, GPIO_OTYPE_OD, PIN_I2C_SCL_AF);   /* AF, open drain, pull-up */
    hal_gpio_config(PIN_I2C_SDA_PORT, PIN_I2C_SDA_PIN, GPIO_MODE_AF, GPIO_PULL_UP, GPIO_OTYPE_OD, PIN_I2C_SDA_AF);
    bus_init();
}

/* wait until a SR1 flag is set. 0 ok, -1 bus error flag, -2 time out */
static int wait_sr1(uint32_t flag) {
    const uint32_t t0 = hal_cycles();
    const uint32_t limit = I2C_TIMEOUT_US * (HAL_CPU_HZ / 1000000u);
    for (;;) {
        const uint32_t sr1 = I2C_SR1(B);
        if (sr1 & flag) return 0;
        if (sr1 & SR1_ERR_MASK) return -1;
        if ((uint32_t)(hal_cycles() - t0) > limit) return -2;
    }
}

static int wait_not_busy(void) {
    const uint32_t t0 = hal_cycles();
    const uint32_t limit = I2C_TIMEOUT_US * (HAL_CPU_HZ / 1000000u);
    while (I2C_SR2(B) & I2C_SR2_BUSY)
        if ((uint32_t)(hal_cycles() - t0) > limit) return -2;
    return 0;
}

static int transfer(uint8_t addr7, uint8_t reg, uint16_t *value) {
    int rc;
    if ((rc = wait_not_busy()) != 0) return rc;
    I2C_CR1(B) = (I2C_CR1(B) & ~I2C_CR1_POS) | I2C_CR1_ACK;
    /* write the register pointer */
    I2C_CR1(B) |= I2C_CR1_START;
    if ((rc = wait_sr1(I2C_SR1_SB)) != 0) return rc;
    I2C_DR(B) = (uint32_t)addr7 << 1;                    /* address + write; writing DR after reading SR1 clears SB */
    if ((rc = wait_sr1(I2C_SR1_ADDR)) != 0) return rc;
    (void)I2C_SR1(B);
    (void)I2C_SR2(B);                                    /* reading SR1 then SR2 clears ADDR */
    if ((rc = wait_sr1(I2C_SR1_TXE)) != 0) return rc;
    I2C_DR(B) = reg;
    if ((rc = wait_sr1(I2C_SR1_BTF)) != 0) return rc;
    /* repeated start, read two bytes. Sequence of RM0090 rev 22 p.845 "For 2-byte reception" and of ST's HAL_I2C_Master_Receive:
     * wait ADDR = 1, set ACK low and POS high, clear ADDR (read SR1 then SR2), wait BTF, set STOP, read DR twice */
    I2C_CR1(B) |= I2C_CR1_START;
    if ((rc = wait_sr1(I2C_SR1_SB)) != 0) return rc;
    I2C_DR(B) = ((uint32_t)addr7 << 1) | 1u;
    if ((rc = wait_sr1(I2C_SR1_ADDR)) != 0) return rc;
    const uint32_t irq = hal_irq_disable();
    I2C_CR1(B) = (I2C_CR1(B) & ~I2C_CR1_ACK) | I2C_CR1_POS;
    (void)I2C_SR1(B);
    (void)I2C_SR2(B);
    hal_irq_restore(irq);
    if ((rc = wait_sr1(I2C_SR1_BTF)) != 0) return rc;
    I2C_CR1(B) |= I2C_CR1_STOP;
    const uint32_t hi = I2C_DR(B);
    const uint32_t lo = I2C_DR(B);
    *value = (uint16_t)((hi << 8) | (lo & 0xFFu));
    return 0;
}

int i2c_read_reg16(uint8_t addr7, uint8_t reg, uint16_t *value) {
    const int rc = transfer(addr7, reg, value);
    if (rc != 0) {
        I2C_CR1(B) |= I2C_CR1_STOP;
        bus_init();                                      /* clears every error flag and a half finished transfer */
    }
    return rc;
}

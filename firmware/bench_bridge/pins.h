/* ALL pin assignments of the bench bridge live in this file, one block per signal. Nothing else in
 * the firmware names a port, a pin, an alternate function or a timer. The signals that depend on the
 * profile (profile.h) have one block per profile.
 *
 * Every pin below is "to be confirmed electrically" on the real board: the header labels of this
 * board are unreliable. Alternate function numbers (AF) and ADC channel numbers come from the STM32F407
 * datasheet tables as remembered, so each is marked: verify against RM0090 or the datasheet.
 *
 * Avoided on purpose: PA13, PA14 (SWD), PA11, PA12 (USB), and PA8, PA3, PA10 (wired to the circuit of
 * another project). PB3, PB4, PA15 (JTAG) are not used either. PA1 is avoided because it could not be
 * located on the header of this board; PA2 is its neighbour on the PA3 side, and PA3 is a pin that is known.
 *
 * Port index: PORT_A = 0, PORT_B = 1, PORT_C = 2 (see hal/regs.h). */
#ifndef PINS_H
#define PINS_H

#include "hal/regs.h"
#include "profile.h"

/* ======================================================================== both profiles */

/* Speed sensor input: edge timestamps by input capture. Open collector sensors (Hall) need the
 * pull-up that is switched on here; push-pull sensors (the IR module) do not mind it.
 * Timer must be a 32 bit one (TIM2 or TIM5) and not the one of the output stage. Optional on the DC bench. */
#define PIN_SPEED_PORT    PORT_A
#define PIN_SPEED_PIN     5u
#define PIN_SPEED_AF      1u         /* TIM2_CH1 on PA5 is AF1: verify against the datasheet */
#define PIN_SPEED_TIM     TIM2_BASE
#define PIN_SPEED_TIM_EN  APB1EN_TIM2
#define PIN_SPEED_CH      1u
#define PIN_SPEED_IRQN    IRQ_TIM2   /* TIM2 global interrupt, number 28: verify against RM0090 */
#define PIN_SPEED_ISR     TIM2_IRQHandler
#define PIN_SPEED_FILTER  3u         /* input filter IC1F: 3 = 8 samples at the timer clock, a 0.5 us glitch filter */

/* Serial link to the PC through a USB-to-TTL adapter: 115200 8N1. 3.3 V logic only. */
#define PIN_UART_TX_PORT  PORT_B
#define PIN_UART_TX_PIN   10u
#define PIN_UART_TX_AF    7u         /* USART3_TX on PB10 is AF7: verify against the datasheet */
#define PIN_UART_RX_PORT  PORT_B
#define PIN_UART_RX_PIN   11u
#define PIN_UART_RX_AF    7u         /* USART3_RX on PB11 is AF7: verify against the datasheet */
#define PIN_UART_BASE     USART3_BASE
#define PIN_UART_EN       APB1EN_USART3
#define PIN_UART_IRQN     IRQ_USART3 /* number 39: verify against RM0090 */
#define PIN_UART_ISR      USART3_IRQHandler
#define PIN_UART_BAUD     115200u

/* Status LED. Not assigned on the real board yet: an external LED with 1 kOhm to ground works.
 * If this pin turns out to drive an on-board LED, it may be active low: set PIN_LED_ACTIVE_HIGH to 0. */
#define PIN_LED_PORT      PORT_A
#define PIN_LED_PIN       6u
#define PIN_LED_ACTIVE_HIGH 1u

#if BR_FW_PROFILE == BR_FW_ESC
/* ======================================================================== ESC profile (brushless) */

/* ESC throttle: servo pulse every 20 ms, 1000 us at throttle 0.
 * Timer must be a 32 bit one (TIM2 or TIM5): the hal counts in 1/16 us with the 16 MHz clock. */
#define PIN_ESC_PORT      PORT_A
#define PIN_ESC_PIN       2u         /* PA2, next to PA3 (known on this board). PA1 was dropped: it could not be found on the header */
#define PIN_ESC_AF        2u         /* TIM5_CH3 on PA2 is AF2: verify against RM0090 */
#define PIN_ESC_TIM       TIM5_BASE
#define PIN_ESC_TIM_EN    APB1EN_TIM5
#define PIN_ESC_CH        3u         /* channel 1..4: TIM5_CH3 */

/* I2C bus of the INA226 (address 0x40). Open drain with the internal pull-up on as well. */
#define PIN_I2C_SCL_PORT  PORT_B
#define PIN_I2C_SCL_PIN   8u
#define PIN_I2C_SCL_AF    4u         /* I2C1_SCL on PB8 is AF4: verify against the datasheet */
#define PIN_I2C_SDA_PORT  PORT_B
#define PIN_I2C_SDA_PIN   9u
#define PIN_I2C_SDA_AF    4u         /* I2C1_SDA on PB9 is AF4: verify against the datasheet */
#define PIN_I2C_BASE      I2C1_BASE
#define PIN_I2C_EN        APB1EN_I2C1
#define PIN_I2C_ADDR_INA226 0x40u    /* 7 bit address, A0 and A1 open */

/* 1-Wire bus of the DS18B20, bit banged. Open drain output with the internal pull-up, plus the
 * external 4.7 kOhm to 3.3 V. Only ONE device may sit on the bus (the ROM is skipped). */
#define PIN_OW_PORT       PORT_C
#define PIN_OW_PIN        1u

#else
/* ======================================================================== DC motor profile (bench v0) */

/* PWM to the driver board: its duty cycle IS the applied throttle. Same pin and timer as the ESC pulse of the other profile.
 * The pin is a plain output held low whenever the motor must be undriven, and the timer output only while RUNNING.
 * The timer must be a 32 bit one (TIM2 or TIM5) and not the speed capture timer. It also paces the ADC sampling (interrupt). */
#define PIN_DC_PWM_PORT   PORT_A
#define PIN_DC_PWM_PIN    2u
#define PIN_DC_PWM_AF     2u         /* TIM5_CH3 on PA2 is AF2: verify against RM0090 */
#define PIN_DC_PWM_TIM    TIM5_BASE
#define PIN_DC_PWM_TIM_EN APB1EN_TIM5
#define PIN_DC_PWM_CH     3u         /* channel 1..4: TIM5_CH3. Channel 1 of the same timer is used as the off-time sample point */
#define PIN_DC_IRQN       IRQ_TIM5   /* TIM5 global interrupt, number 50: verify against RM0090 */
#define PIN_DC_ISR        TIM5_IRQHandler

/* Static outputs to the driver: two direction inputs and one enable or standby input. What each one is wired to depends on
 * the driver family (docs/bench/BRIDGE.md, driver table). All three rest at low in every family, so a pull-down resistor to
 * ground on each driver input keeps the motor undriven while the pins float (power-up, reset). */
#define PIN_DC_DIR1_PORT  PORT_B
#define PIN_DC_DIR1_PIN   12u
#define PIN_DC_DIR2_PORT  PORT_B
#define PIN_DC_DIR2_PIN   13u
#define PIN_DC_EN_PORT    PORT_B
#define PIN_DC_EN_PIN     14u

/* ADC1 inputs, all referenced to the MCU ground, which must be the SUPPLY side of the shunt (docs/bench/BRIDGE.md).
 * Channel numbers: PB0 = IN8, PB1 = IN9, PC0 = IN10 (verify against the datasheet). */
#define PIN_ADC_BUS_PORT  PORT_B     /* bus voltage through a divider */
#define PIN_ADC_BUS_PIN   0u
#define PIN_ADC_BUS_CH    8u
#define PIN_ADC_CUR_PORT  PORT_B     /* motor current: the voltage over the low-side shunt */
#define PIN_ADC_CUR_PIN   1u
#define PIN_ADC_CUR_CH    9u
#define PIN_ADC_EMF_PORT  PORT_C     /* motor terminal voltage through a divider, for the back-EMF */
#define PIN_ADC_EMF_PIN   0u
#define PIN_ADC_EMF_CH    10u

#endif
#endif

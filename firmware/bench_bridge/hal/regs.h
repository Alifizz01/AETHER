/* The few STM32F407 register definitions the bridge needs, written by hand from RM0090 (no vendor
 * headers). None of this has run on the chip. Values marked "verify against RM0090" are from memory. */
#ifndef HAL_REGS_H
#define HAL_REGS_H

#include <stdint.h>

#define REG32(a) (*(volatile uint32_t *)(a))

/* ---- core (ARM Cortex-M4, not in RM0090 but in the Cortex-M4 generic user guide / PM0214) */
#define SYST_CSR  REG32(0xE000E010u)
#define SYST_RVR  REG32(0xE000E014u)
#define SYST_CVR  REG32(0xE000E018u)
#define NVIC_ISER(n) REG32(0xE000E100u + 4u * ((n) / 32u))   /* enable interrupt n: write 1u << (n % 32) */
#define DEMCR     REG32(0xE000EDFCu)                          /* bit 24 TRCENA */
#define DWT_CTRL  REG32(0xE0001000u)                          /* bit 0 CYCCNTENA */
#define DWT_CYCCNT REG32(0xE0001004u)
#define DBGMCU_APB1_FZ REG32(0xE0042008u)                     /* verify against RM0090: bit 12 DBG_IWDG_STOP */

/* ---- RCC */
#define RCC_BASE   0x40023800u
#define RCC_CR     REG32(RCC_BASE + 0x00u)                    /* bit 0 HSION, bit 1 HSIRDY */
#define RCC_CFGR   REG32(RCC_BASE + 0x08u)                    /* bits 3:2 SWS, bits 1:0 SW (00 = HSI) */
#define RCC_AHB1ENR REG32(RCC_BASE + 0x30u)                   /* bit n: GPIO port n (A = 0) */
#define RCC_APB1ENR REG32(RCC_BASE + 0x40u)
#define RCC_APB2ENR REG32(RCC_BASE + 0x44u)                   /* bit 8 ADC1EN */
#define RCC_CSR    REG32(RCC_BASE + 0x74u)                    /* verify against RM0090: bit 29 IWDGRSTF, bit 24 RMVF */
#define RCC_CSR_IWDGRSTF (1u << 29)
#define RCC_CSR_RMVF     (1u << 24)

/* ---- GPIO. Port index: A = 0, B = 1, C = 2 ... */
#define GPIO_BASE(port) (0x40020000u + 0x400u * (port))
#define GPIO_MODER(p)   REG32(GPIO_BASE(p) + 0x00u)           /* 2 bits per pin: 0 input, 1 output, 2 AF, 3 analog */
#define GPIO_OTYPER(p)  REG32(GPIO_BASE(p) + 0x04u)           /* 1 = open drain */
#define GPIO_OSPEEDR(p) REG32(GPIO_BASE(p) + 0x08u)
#define GPIO_PUPDR(p)   REG32(GPIO_BASE(p) + 0x0Cu)           /* 0 none, 1 pull-up, 2 pull-down */
#define GPIO_IDR(p)     REG32(GPIO_BASE(p) + 0x10u)
#define GPIO_BSRR(p)    REG32(GPIO_BASE(p) + 0x18u)           /* bit n sets, bit n+16 resets */
#define GPIO_AFRL(p)    REG32(GPIO_BASE(p) + 0x20u)
#define GPIO_AFRH(p)    REG32(GPIO_BASE(p) + 0x24u)
#define PORT_A 0u
#define PORT_B 1u
#define PORT_C 2u
#define PORT_D 3u
#define PORT_E 4u

/* ---- peripheral base addresses (RM0090 memory map) and their clock enable bits */
#define TIM2_BASE   0x40000000u
#define TIM3_BASE   0x40000400u
#define TIM4_BASE   0x40000800u
#define TIM5_BASE   0x40000C00u
#define USART3_BASE 0x40004800u
#define I2C1_BASE   0x40005400u
#define IWDG_BASE   0x40003000u
#define APB1EN_TIM2   (1u << 0)
#define APB1EN_TIM3   (1u << 1)
#define APB1EN_TIM4   (1u << 2)
#define APB1EN_TIM5   (1u << 3)
#define APB1EN_USART3 (1u << 18)
#define APB1EN_I2C1   (1u << 21)

/* ---- interrupt numbers (RM0090 vector table). Vector slot = 16 + number. */
#define IRQ_TIM2    28u
#define IRQ_TIM3    29u
#define IRQ_TIM4    30u
#define IRQ_TIM5    50u
#define IRQ_USART3  39u
#define IRQ_COUNT   82u

/* ---- general purpose timers TIM2..TIM5 (RM0090 chapter 18). TIM2 and TIM5 are 32 bit. */
#define TIM_CR1(b)   REG32((b) + 0x00u)       /* bit 0 CEN, bit 7 ARPE */
#define TIM_DIER(b)  REG32((b) + 0x0Cu)       /* bit n CCnIE */
#define TIM_SR(b)    REG32((b) + 0x10u)       /* bit n CCnIF, bit 8+n CCnOF; write 0 to clear */
#define TIM_EGR(b)   REG32((b) + 0x14u)       /* bit 0 UG */
#define TIM_CCMR1(b) REG32((b) + 0x18u)
#define TIM_CCMR2(b) REG32((b) + 0x1Cu)
#define TIM_CCER(b)  REG32((b) + 0x20u)       /* bit 4(n-1) CCnE, bit 4(n-1)+1 CCnP */
#define TIM_CNT(b)   REG32((b) + 0x24u)
#define TIM_PSC(b)   REG32((b) + 0x28u)
#define TIM_ARR(b)   REG32((b) + 0x2Cu)
#define TIM_CCR(b, n) REG32((b) + 0x34u + 4u * ((n) - 1u))   /* CCR1 at 0x34 ... CCR4 at 0x40 */

/* ---- USART3 (RM0090 chapter 30) */
#define USART_SR(b)  REG32((b) + 0x00u)       /* bit 0 PE, 1 FE, 2 NF, 3 ORE, 5 RXNE, 6 TC, 7 TXE */
#define USART_DR(b)  REG32((b) + 0x04u)
#define USART_BRR(b) REG32((b) + 0x08u)
#define USART_CR1(b) REG32((b) + 0x0Cu)       /* bit 2 RE, 3 TE, 5 RXNEIE, 7 TXEIE, 13 UE */

/* ---- I2C1 (RM0090 chapter 27) */
#define I2C_CR1(b)   REG32((b) + 0x00u)       /* 0 PE, 8 START, 9 STOP, 10 ACK, 11 POS, 15 SWRST */
#define I2C_CR2(b)   REG32((b) + 0x04u)       /* bits 5:0 FREQ in MHz */
#define I2C_DR(b)    REG32((b) + 0x10u)
#define I2C_SR1(b)   REG32((b) + 0x14u)       /* 0 SB, 1 ADDR, 2 BTF, 6 RXNE, 7 TXE, 8 BERR, 9 ARLO, 10 AF, 11 OVR, 14 TIMEOUT */
#define I2C_SR2(b)   REG32((b) + 0x18u)       /* 0 MSL, 1 BUSY */
#define I2C_CCR(b)   REG32((b) + 0x1Cu)
#define I2C_TRISE(b) REG32((b) + 0x20u)

/* ---- ADC1 (RM0090 chapter 13). The register offsets are the ones of Takt/stm32/build.py, which ran on this board. */
#define ADC1_BASE   0x40012000u
#define ADC_SR      REG32(ADC1_BASE + 0x00u)  /* bit 1 EOC (cleared by reading DR), bit 4 STRT, bit 5 OVR; write 0 to clear */
#define ADC_CR2     REG32(ADC1_BASE + 0x08u)  /* bit 0 ADON, bit 30 SWSTART */
#define ADC_SMPR1   REG32(ADC1_BASE + 0x0Cu)  /* 3 bits per channel, channels 10 to 18 */
#define ADC_SMPR2   REG32(ADC1_BASE + 0x10u)  /* 3 bits per channel, channels 0 to 9 */
#define ADC_SQR1    REG32(ADC1_BASE + 0x2Cu)  /* bits 23:20 = number of conversions - 1 */
#define ADC_SQR3    REG32(ADC1_BASE + 0x34u)  /* bits 4:0 = channel of the first conversion */
#define ADC_DR      REG32(ADC1_BASE + 0x4Cu)  /* 12 bit result, right aligned */
#define ADC_CCR     REG32(0x40012304u)        /* bits 17:16 ADCPRE: 00 = PCLK2 / 2 = 8 MHz ADC clock (verify against RM0090) */
#define APB2EN_ADC1 (1u << 8)

/* ---- independent watchdog (RM0090 chapter 20) */
#define IWDG_KR  REG32(IWDG_BASE + 0x00u)     /* 0xCCCC start, 0x5555 unlock PR / RLR, 0xAAAA reload */
#define IWDG_PR  REG32(IWDG_BASE + 0x04u)     /* 3 = divide by 32 */
#define IWDG_RLR REG32(IWDG_BASE + 0x08u)
#define IWDG_SR  REG32(IWDG_BASE + 0x0Cu)     /* bit 0 PVU, bit 1 RVU */

#endif

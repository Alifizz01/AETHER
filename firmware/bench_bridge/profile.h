/* The hardware profile of this build: what is connected to the STM32. Chosen by build.ps1 (-Profile).
 *
 *   BR_FW_ESC       brushless motor with a hobby ESC (servo pulse), INA226, DS18B20, speed sensor
 *   BR_FW_DCMOTOR   brushed DC motor behind an H-bridge board, the STM32's own ADC, no temperature sensor (bench v0)
 *
 * What differs lives here and in pins.h (one pin block per profile), in hal_pwm.c (ESC output) against hal_dcmotor.c
 * (DC output), and in the two default configurations of core/conv.c. Protocol, supervisor, tick function, serial link,
 * watchdog and status word are common. */
#ifndef PROFILE_H
#define PROFILE_H

#define BR_FW_ESC       1
#define BR_FW_DCMOTOR   2

#ifndef BR_FW_PROFILE
#define BR_FW_PROFILE BR_FW_DCMOTOR           /* the default profile */
#endif
#if BR_FW_PROFILE != BR_FW_ESC && BR_FW_PROFILE != BR_FW_DCMOTOR
#error "BR_FW_PROFILE must be BR_FW_ESC or BR_FW_DCMOTOR (build.ps1 -Profile)"
#endif

/* DC motor profile: which driver family the firmware is wired for (BR_DRV_* of core/bridge_core.h:
 * 0 DRV8833, 1 L9110, 2 L298N, 3 TB6612). Chosen by build.ps1 -Driver. */
#ifndef BR_FW_DC_DRIVER
#define BR_FW_DC_DRIVER 0
#endif

/* DC motor profile: sampling of the ADC, tied to the PWM (counts of the 16 MHz timer, see docs/bench/BRIDGE.md) */
#define DC_ADC_SMP_ON          1u   /* sample time code of the current and bus channels: 1 = 15 ADC clock cycles (ST LL_ADC_SAMPLINGTIME_15CYCLES) */
#define DC_ADC_SMP_EMF         2u   /* sample time code of the motor terminal: 2 = 28 cycles (LL_ADC_SAMPLINGTIME_28CYCLES) */
#define DC_EMF_LEAD_TICKS      96u  /* BR_EMF_IN_PWM only: the off-time sample starts this many timer ticks before the end of the period (96 = 6 us) */
#define DC_WIN_AVG             4u   /* BR_EMF_WINDOW: conversions summed in each of the two terminal samples of a window */
#define DC_ADC_SPIN            400u /* loop passes to wait for one conversion: about 100 us at most, then the ADC counts as failed */

#endif

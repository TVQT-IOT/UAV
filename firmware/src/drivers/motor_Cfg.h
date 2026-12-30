#ifndef MOTOR_CFG_H
#define MOTOR_CFG_H

#include "app_Cfg.h"

#define MOTOR_COUNT                 4U
#define MOTOR_MAX_CORE_CLOCK_HZ      72000000UL
/* Bench test keeps the original 50 Hz. Flight control needs a faster frame:
 * BLHeli_S accepts 1000-2000 us PWM at 400 Hz (period 2500 us). */
#if (APP_MODE == APP_MODE_FLIGHT)
#define MOTOR_PWM_FREQUENCY_HZ       400U
#else
#define MOTOR_PWM_FREQUENCY_HZ       50U
#endif
#define MOTOR_PWM_MIN_PULSE_US       1000U
#define MOTOR_PWM_MAX_PULSE_US       2000U
#define MOTOR_PWM_STOP_PULSE_US      MOTOR_PWM_MIN_PULSE_US
#define MOTOR_BENCH_M1_START_PULSE_US 1165U
#define MOTOR_BENCH_M2_START_PULSE_US 1150U
#define MOTOR_BENCH_M3_START_PULSE_US 1165U
#define MOTOR_BENCH_M4_START_PULSE_US 1343U

#define MOTOR_CURRENT_ADC_CHANNEL   4U
#define MOTOR_CURRENT_ADC_MAX       4095U
#define MOTOR_ADC_REFERENCE_MV      3300U

#define MOTOR_PWM_RAMP_INTERVAL_MS    5U
#define MOTOR_PWM_RAMP_UP_STEP_US     5U
#define MOTOR_PWM_RAMP_DOWN_STEP_US   10U

/* Shared by MOTOR_BENCH and FLIGHT. Only a fresh '.' keeps the link alive. */
#define MOTOR_LINK_TIMEOUT_MS        1000U
#define MOTOR_STOP_HOLD_MS           100U
/* FLIGHT only: stop independently of the main loop if PWM updates stall. */
#define MOTOR_FLIGHT_UPDATE_TIMEOUT_MS 25U

#if (MOTOR_LINK_TIMEOUT_MS <= MOTOR_STOP_HOLD_MS) || \
    (MOTOR_STOP_HOLD_MS <= (1000UL / MOTOR_PWM_FREQUENCY_HZ))
#error STOP hold must exceed one PWM frame and be shorter than the link timeout
#endif

/* Keep the ESC at minimum pulse while it arms. */
#define MOTOR_ESC_ARM_TIME_MS        2000U

#if ((1000000UL / MOTOR_PWM_FREQUENCY_HZ) <= (MOTOR_PWM_MAX_PULSE_US + 100UL))
#error PWM period must be longer than the maximum ESC pulse
#endif

#endif

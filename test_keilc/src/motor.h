#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

typedef enum
{
    MOTOR_CH1 = 0,
    MOTOR_CH2,
    MOTOR_CH3,
    MOTOR_CH4,
    MOTOR_CHANNEL_COUNT
} Motor_Channel_t;

typedef enum
{
    MOTOR_OK = 0,
    MOTOR_ERR_NOT_INITIALIZED,
    MOTOR_ERR_CHANNEL,
    MOTOR_ERR_PULSE_RANGE,
    MOTOR_ERR_ADC_TIMEOUT,
    MOTOR_ERR_CLOCK,
    MOTOR_ERR_ARGUMENT
} Motor_Status_t;

Motor_Status_t Motor_Init(void);
Motor_Status_t Motor_SetPulseUs(Motor_Channel_t channel, uint16_t pulse_us);
Motor_Status_t Motor_SetPulseUsImmediate(Motor_Channel_t channel,
                                         uint16_t pulse_us);
Motor_Status_t Motor_SetAllPulseUs(uint16_t pulse_us);
/* Write all four outputs at once, no ramp (used by the flight controller). */
Motor_Status_t Motor_WriteAllImmediate(const uint16_t pulse_us[MOTOR_CHANNEL_COUNT]);
Motor_Status_t Motor_Update(void);
void Motor_Stop(void);
Motor_Status_t Motor_ReadCurrentRaw(uint16_t *raw_value);
Motor_Status_t Motor_ReadCurrentMillivolts(uint16_t *millivolts);
Motor_Status_t Motor_Arm(void);
uint16_t Motor_GetActualPulseUs(Motor_Channel_t channel);

#endif

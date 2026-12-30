#ifndef ATTITUDE_PREVIEW_H
#define ATTITUDE_PREVIEW_H

#include "motor_Cfg.h"
#include "pid.h"

typedef struct
{
    PID_t rate[3];
} AttitudePreview_t;

void AttitudePreview_Init(AttitudePreview_t *preview);
void AttitudePreview_Reset(AttitudePreview_t *preview);
/* Returns validated predicted pulses only; never writes a timer. */
uint8_t AttitudePreview_Update(AttitudePreview_t *preview, const AHRS_t *ahrs,
                               const float gyro_dps[3], float dt,
                               uint16_t pulses[MOTOR_COUNT]);
float AttitudePreview_Mix(float collective, const float correction[3],
                          float motors[MOTOR_COUNT]);

#endif

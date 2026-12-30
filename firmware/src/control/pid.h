#ifndef PID_H
#define PID_H

#include <stdint.h>

#include "ahrs.h"

/*
 * PID with:
 *  - derivative on measurement (no kick when the setpoint jumps),
 *  - PT1 low-pass on the D term,
 *  - integrator clamp + conditional integration (anti-windup),
 *  - output clamp.
 */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float output_limit;

    float integral;
    float previous_measurement;
    float p_term;
    float i_term;
    float d_term;
    float output;
    PT1_Filter_t d_filter;
    uint8_t has_previous;
} PID_t;

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit, float d_cutoff_hz);
void PID_SetGains(PID_t *pid, float kp, float ki, float kd);
void PID_Reset(PID_t *pid);
/* allow_integral = 0 clears and disables the integrator. */
float PID_Update(PID_t *pid, float setpoint, float measurement, float dt,
                 uint8_t allow_integral);
/* Reject this step's integral increment if it pushes farther into a mixer limit. */
uint8_t PID_RejectIntegralIfLimited(PID_t *pid, float previous_integral,
                                    float applied_output);

#endif

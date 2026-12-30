#include "pid.h"

static float PID_Clamp(float value, float limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit, float d_cutoff_hz)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral_limit = integral_limit;
    pid->output_limit = output_limit;
    PT1_Init(&pid->d_filter, d_cutoff_hz);
    PID_Reset(pid);
}

void PID_SetGains(PID_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->previous_measurement = 0.0f;
    pid->p_term = 0.0f;
    pid->i_term = 0.0f;
    pid->d_term = 0.0f;
    pid->output = 0.0f;
    pid->has_previous = 0U;
    PT1_Reset(&pid->d_filter, 0.0f);
}

float PID_Update(PID_t *pid, float setpoint, float measurement, float dt,
                 uint8_t allow_integral)
{
    float error = setpoint - measurement;
    float derivative = 0.0f;
    float unclamped;

    if (dt <= 0.0f)
    {
        return pid->output;
    }

    pid->p_term = pid->kp * error;

    if (pid->has_previous != 0U)
    {
        derivative = -(measurement - pid->previous_measurement) / dt;
    }
    pid->previous_measurement = measurement;
    pid->has_previous = 1U;
    pid->d_term = pid->kd * PT1_Apply(&pid->d_filter, derivative, dt);

    if ((allow_integral != 0U) && (pid->ki != 0.0f))
    {
        float candidate = pid->integral + pid->ki * error * dt;
        float trial = pid->p_term + candidate + pid->d_term;

        /* Do not wind up further while the output is saturated. */
        if (!(((trial > pid->output_limit) && (error > 0.0f)) ||
              ((trial < -pid->output_limit) && (error < 0.0f))))
        {
            pid->integral = PID_Clamp(candidate, pid->integral_limit);
        }
    }
    else if (allow_integral == 0U)
    {
        pid->integral = 0.0f;
    }
    pid->i_term = pid->integral;

    unclamped = pid->p_term + pid->i_term + pid->d_term;
    pid->output = PID_Clamp(unclamped, pid->output_limit);
    return pid->output;
}

uint8_t PID_RejectIntegralIfLimited(PID_t *pid, float previous_integral,
                                    float applied_output)
{
    float blocked = pid->output - applied_output;
    float step = pid->integral - previous_integral;

    if (((blocked > 0.0f) && (step > 0.0f)) ||
        ((blocked < 0.0f) && (step < 0.0f)))
    {
        pid->integral = previous_integral;
        pid->i_term = previous_integral;
        pid->output = PID_Clamp(pid->p_term + pid->i_term + pid->d_term,
                                pid->output_limit);
        return 1U;
    }
    return 0U;
}

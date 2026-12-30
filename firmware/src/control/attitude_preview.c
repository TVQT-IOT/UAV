#include "attitude_preview.h"

#include "flight_Cfg.h"

static const float mix_roll[MOTOR_COUNT] = {-1.0f, 1.0f, -1.0f, 1.0f};
static const float mix_pitch[MOTOR_COUNT] = {1.0f, 1.0f, -1.0f, -1.0f};
static const float mix_yaw[MOTOR_COUNT] = {
    (float)(-FLIGHT_M1_DIR), (float)(-FLIGHT_M2_DIR),
    (float)(-FLIGHT_M3_DIR), (float)(-FLIGHT_M4_DIR)
};

static float Clamp(float value, float low, float high)
{
    return (value < low) ? low : ((value > high) ? high : value);
}

void AttitudePreview_Init(AttitudePreview_t *preview)
{
    PID_Init(&preview->rate[0], FLIGHT_RATE_RP_KP, FLIGHT_RATE_RP_KI,
             FLIGHT_RATE_RP_KD, FLIGHT_RATE_RP_I_LIMIT,
             FLIGHT_RATE_RP_OUT_LIMIT, FLIGHT_D_LPF_HZ);
    preview->rate[1] = preview->rate[0];
    PID_Init(&preview->rate[2], FLIGHT_RATE_Y_KP, FLIGHT_RATE_Y_KI,
             FLIGHT_RATE_Y_KD, FLIGHT_RATE_Y_I_LIMIT,
             FLIGHT_RATE_Y_OUT_LIMIT, FLIGHT_D_LPF_HZ);
}

void AttitudePreview_Reset(AttitudePreview_t *preview)
{
    uint8_t axis;

    for (axis = 0U; axis < 3U; axis++)
    {
        PID_Reset(&preview->rate[axis]);
    }
}

float AttitudePreview_Mix(float collective, const float correction[3],
                          float motors[MOTOR_COUNT])
{
    const float floor = FLIGHT_IDLE_THROTTLE;
    float low = 0.0f;
    float high = 0.0f;
    float scale = 1.0f;
    uint8_t motor;

    collective = Clamp(collective, floor, 1000.0f);
    for (motor = 0U; motor < MOTOR_COUNT; motor++)
    {
        float adjust = correction[0] * mix_roll[motor] +
                       correction[1] * mix_pitch[motor] +
                       correction[2] * mix_yaw[motor];

        motors[motor] = adjust;
        low = (adjust < low) ? adjust : low;
        high = (adjust > high) ? adjust : high;
    }
    /* Common scaling preserves torque ratios and never raises collective. */
    if ((collective + low) < floor)
    {
        scale = (collective - floor) / -low;
    }
    if ((high - low) * scale > (1000.0f - floor))
    {
        scale = (1000.0f - floor) / (high - low);
    }
    if ((collective + high * scale) > 1000.0f)
    {
        collective = 1000.0f - high * scale;
    }
    for (motor = 0U; motor < MOTOR_COUNT; motor++)
    {
        motors[motor] = Clamp(collective + scale * motors[motor], floor, 1000.0f);
    }
    return scale;
}

uint8_t AttitudePreview_Update(AttitudePreview_t *preview, const AHRS_t *ahrs,
                               const float gyro_dps[3], float dt,
                               uint16_t pulses[MOTOR_COUNT])
{
    float setpoints[3];
    float old_i[3];
    float correction[3];
    float motors[MOTOR_COUNT];
    float scale;
    uint8_t i;
    uint8_t remix = 0U;

    setpoints[0] = Clamp(-FLIGHT_ANGLE_KP * ahrs->roll_deg,
                         -FLIGHT_MAX_RATE_DPS, FLIGHT_MAX_RATE_DPS);
    setpoints[1] = Clamp(-FLIGHT_ANGLE_KP * ahrs->pitch_deg,
                         -FLIGHT_MAX_RATE_DPS, FLIGHT_MAX_RATE_DPS);
    setpoints[2] = 0.0f;
    for (i = 0U; i < 3U; i++)
    {
        old_i[i] = preview->rate[i].integral;
        correction[i] = PID_Update(&preview->rate[i], setpoints[i], gyro_dps[i], dt, 1U);
    }
    scale = AttitudePreview_Mix(FLIGHT_PREVIEW_COLLECTIVE, correction, motors);
    if (scale < 1.0f)
    {
        for (i = 0U; i < 3U; i++)
        {
            remix |= PID_RejectIntegralIfLimited(&preview->rate[i], old_i[i], correction[i] * scale);
            correction[i] = preview->rate[i].output;
        }
        if (remix != 0U)
        {
            (void)AttitudePreview_Mix(FLIGHT_PREVIEW_COLLECTIVE, correction, motors);
        }
    }
    for (i = 0U; i < MOTOR_COUNT; i++)
    {
        if (!(motors[i] >= 0.0f && motors[i] <= 1000.0f))
        {
            return 0U;
        }
    }
    for (i = 0U; i < MOTOR_COUNT; i++)
    {
        pulses[i] = (uint16_t)((float)MOTOR_PWM_MIN_PULSE_US + motors[i] *
            ((MOTOR_PWM_MAX_PULSE_US - MOTOR_PWM_MIN_PULSE_US) / 1000.0f));
    }
    return 1U;
}

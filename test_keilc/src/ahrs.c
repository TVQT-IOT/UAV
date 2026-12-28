#include "ahrs.h"

#include <math.h>

#include "ahrs_Cfg.h"

#define AHRS_DEG_TO_RAD   0.017453292519943f
#define AHRS_RAD_TO_DEG   57.29577951308232f
#define AHRS_GRAVITY      9.80665f
#define AHRS_PI           3.14159265358979f

/* ------------------------------------------------------------------------ */
/* PT1 low-pass                                                             */
/* ------------------------------------------------------------------------ */

void PT1_Init(PT1_Filter_t *filter, float cutoff_hz)
{
    filter->state = 0.0f;
    filter->cutoff_hz = cutoff_hz;
    filter->initialized = 0U;
}

float PT1_Apply(PT1_Filter_t *filter, float input, float dt)
{
    float rc;
    float alpha;

    if ((filter->initialized == 0U) || (filter->cutoff_hz <= 0.0f))
    {
        filter->state = input;
        filter->initialized = 1U;
        return input;
    }

    rc = 1.0f / (2.0f * AHRS_PI * filter->cutoff_hz);
    alpha = dt / (rc + dt);
    filter->state += alpha * (input - filter->state);
    return filter->state;
}

void PT1_Reset(PT1_Filter_t *filter, float value)
{
    filter->state = value;
    filter->initialized = 1U;
}

/* ------------------------------------------------------------------------ */
/* Attitude                                                                 */
/* ------------------------------------------------------------------------ */

void AHRS_MapToBody(const float sensor[3], float body[3])
{
    body[0] = AHRS_BODY_X_SIGN * sensor[AHRS_BODY_X_SRC];
    body[1] = AHRS_BODY_Y_SIGN * sensor[AHRS_BODY_Y_SRC];
    body[2] = AHRS_BODY_Z_SIGN * sensor[AHRS_BODY_Z_SRC];
}

/*
 * Accelerometer measures specific force f = -g. In FRD at rest level,
 * f = (0, 0, -1 g).  roll = atan2(-fy, -fz), pitch = atan2(fx, |f_yz|).
 */
void AHRS_AccelAngles(const float accel_body_g[3],
                      float *roll_deg, float *pitch_deg)
{
    float fx = accel_body_g[0];
    float fy = accel_body_g[1];
    float fz = accel_body_g[2];

    *roll_deg = atan2f(-fy, -fz) * AHRS_RAD_TO_DEG;
    *pitch_deg = atan2f(fx, sqrtf(fy * fy + fz * fz)) * AHRS_RAD_TO_DEG;
}

static void AHRS_ComputeEuler(AHRS_t *ahrs)
{
    float q0 = ahrs->q[0];
    float q1 = ahrs->q[1];
    float q2 = ahrs->q[2];
    float q3 = ahrs->q[3];
    float sin_pitch = 2.0f * (q0 * q2 - q3 * q1);

    if (sin_pitch > 1.0f)
    {
        sin_pitch = 1.0f;
    }
    else if (sin_pitch < -1.0f)
    {
        sin_pitch = -1.0f;
    }

    ahrs->roll_deg = atan2f(2.0f * (q0 * q1 + q2 * q3),
                            1.0f - 2.0f * (q1 * q1 + q2 * q2)) * AHRS_RAD_TO_DEG;
    ahrs->pitch_deg = asinf(sin_pitch) * AHRS_RAD_TO_DEG;
    ahrs->yaw_deg = atan2f(2.0f * (q0 * q3 + q1 * q2),
                           1.0f - 2.0f * (q2 * q2 + q3 * q3)) * AHRS_RAD_TO_DEG;
}

void AHRS_Reset(AHRS_t *ahrs, const float accel_body_g[3])
{
    float roll_deg;
    float pitch_deg;
    float cr;
    float sr;
    float cp;
    float sp;

    AHRS_AccelAngles(accel_body_g, &roll_deg, &pitch_deg);
    cr = cosf(roll_deg * AHRS_DEG_TO_RAD * 0.5f);
    sr = sinf(roll_deg * AHRS_DEG_TO_RAD * 0.5f);
    cp = cosf(pitch_deg * AHRS_DEG_TO_RAD * 0.5f);
    sp = sinf(pitch_deg * AHRS_DEG_TO_RAD * 0.5f);

    /* yaw = 0 */
    ahrs->q[0] = cr * cp;
    ahrs->q[1] = sr * cp;
    ahrs->q[2] = cr * sp;
    ahrs->q[3] = -sr * sp;
    ahrs->integral[0] = 0.0f;
    ahrs->integral[1] = 0.0f;
    ahrs->integral[2] = 0.0f;
    ahrs->elapsed_s = 0.0f;
    ahrs->accel_used = 0U;
    AHRS_ComputeEuler(ahrs);
}

/* Mahony complementary filter (adapted from Madgwick's MahonyAHRS). */
void AHRS_Update(AHRS_t *ahrs, const float gyro_body_dps[3],
                 const float accel_body_g[3], float dt)
{
    float q0 = ahrs->q[0];
    float q1 = ahrs->q[1];
    float q2 = ahrs->q[2];
    float q3 = ahrs->q[3];
    float gx = gyro_body_dps[0] * AHRS_DEG_TO_RAD;
    float gy = gyro_body_dps[1] * AHRS_DEG_TO_RAD;
    float gz = gyro_body_dps[2] * AHRS_DEG_TO_RAD;
    float norm_sq = accel_body_g[0] * accel_body_g[0] +
                    accel_body_g[1] * accel_body_g[1] +
                    accel_body_g[2] * accel_body_g[2];
    float kp = (ahrs->elapsed_s < AHRS_STARTUP_TIME_S) ?
        AHRS_KP_STARTUP : AHRS_KP;
    float qa;
    float qb;
    float qc;
    float recip_norm;

    ahrs->accel_used = 0U;
    if ((norm_sq > (AHRS_ACC_MIN_G * AHRS_ACC_MIN_G)) &&
        (norm_sq < (AHRS_ACC_MAX_G * AHRS_ACC_MAX_G)))
    {
        /* Measured gravity direction (down) in body = -f / |f|. */
        float ax;
        float ay;
        float az;
        float vx;
        float vy;
        float vz;
        float ex;
        float ey;
        float ez;

        recip_norm = 1.0f / sqrtf(norm_sq);
        ax = -accel_body_g[0] * recip_norm;
        ay = -accel_body_g[1] * recip_norm;
        az = -accel_body_g[2] * recip_norm;

        /* Estimated earth Z (down) axis expressed in body frame. */
        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        ex = ay * vz - az * vy;
        ey = az * vx - ax * vz;
        ez = ax * vy - ay * vx;

        if ((AHRS_KI > 0.0f) && (ahrs->elapsed_s >= AHRS_STARTUP_TIME_S))
        {
            ahrs->integral[0] += AHRS_KI * ex * dt;
            ahrs->integral[1] += AHRS_KI * ey * dt;
            ahrs->integral[2] += AHRS_KI * ez * dt;
        }
        gx += kp * ex + ahrs->integral[0];
        gy += kp * ey + ahrs->integral[1];
        gz += kp * ez + ahrs->integral[2];
        ahrs->accel_used = 1U;
    }
    else
    {
        gx += ahrs->integral[0];
        gy += ahrs->integral[1];
        gz += ahrs->integral[2];
    }

    /* Integrate q_dot = 0.5 * q (x) omega */
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    qa = q0;
    qb = q1;
    qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += (qa * gx + qc * gz - q3 * gy);
    q2 += (qa * gy - qb * gz + q3 * gx);
    q3 += (qa * gz + qb * gy - qc * gx);

    recip_norm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    ahrs->q[0] = q0 * recip_norm;
    ahrs->q[1] = q1 * recip_norm;
    ahrs->q[2] = q2 * recip_norm;
    ahrs->q[3] = q3 * recip_norm;

    ahrs->elapsed_s += dt;
    AHRS_ComputeEuler(ahrs);
}

float AHRS_GetVerticalAccel(const AHRS_t *ahrs, const float accel_body_g[3])
{
    float q0 = ahrs->q[0];
    float q1 = ahrs->q[1];
    float q2 = ahrs->q[2];
    float q3 = ahrs->q[3];
    /* Third row of body->earth rotation: earth Z (down) component. */
    float f_down = 2.0f * (q1 * q3 - q0 * q2) * accel_body_g[0] +
                   2.0f * (q0 * q1 + q2 * q3) * accel_body_g[1] +
                   (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * accel_body_g[2];

    /* At rest f_down = -1 g.  Up acceleration = -(f_down + 1 g). */
    return -(f_down + 1.0f) * AHRS_GRAVITY;
}

/* ------------------------------------------------------------------------ */
/* Altitude complementary filter                                            */
/* ------------------------------------------------------------------------ */

void Alt_Init(AltEstimator_t *alt)
{
    alt->altitude_m = 0.0f;
    alt->velocity_mps = 0.0f;
    alt->baro_altitude_m = 0.0f;
    PT1_Init(&alt->baro_lpf, ALT_BARO_LPF_HZ);
    alt->initialized = 0U;
}

void Alt_Predict(AltEstimator_t *alt, float vertical_accel_mps2, float dt)
{
    float error;

    if (alt->initialized == 0U)
    {
        return;
    }
    error = alt->baro_altitude_m - alt->altitude_m;
    /* h' = v + 2w*e ;  v' = a + w^2*e */
    alt->velocity_mps += (vertical_accel_mps2 +
                          ALT_FILTER_OMEGA * ALT_FILTER_OMEGA * error) * dt;
    alt->altitude_m += (alt->velocity_mps +
                        2.0f * ALT_FILTER_OMEGA * error) * dt;
}

void Alt_Correct(AltEstimator_t *alt, float baro_altitude_m, float dt_baro)
{
    alt->baro_altitude_m = PT1_Apply(&alt->baro_lpf, baro_altitude_m, dt_baro);
    if (alt->initialized == 0U)
    {
        alt->altitude_m = alt->baro_altitude_m;
        alt->velocity_mps = 0.0f;
        alt->initialized = 1U;
    }
}

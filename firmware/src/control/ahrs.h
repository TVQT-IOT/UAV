#ifndef AHRS_H
#define AHRS_H

#include <stdint.h>

/* -------- First-order (PT1) low-pass filter -------- */
typedef struct
{
    float state;
    float cutoff_hz;
    uint8_t initialized;
} PT1_Filter_t;

void PT1_Init(PT1_Filter_t *filter, float cutoff_hz);
float PT1_Apply(PT1_Filter_t *filter, float input, float dt);
void PT1_Reset(PT1_Filter_t *filter, float value);

/* -------- Mahony attitude filter (quaternion, body FRD / earth NED) ------ */
typedef struct
{
    float q[4];             /* body -> earth quaternion  (w, x, y, z) */
    float integral[3];      /* learned gyro bias (rad/s)              */
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float elapsed_s;
    uint8_t accel_used;     /* 1 = last update used accel correction */
} AHRS_t;

/* Map a sensor-frame vector (ICM axes) to the body frame (FRD). */
void AHRS_MapToBody(const float sensor[3], float body[3]);
/* Initialise attitude from one accelerometer sample (body frame, g). */
void AHRS_Reset(AHRS_t *ahrs, const float accel_body_g[3]);
/* gyro in dps (body), accel in g (body specific force), dt in seconds. */
void AHRS_Update(AHRS_t *ahrs, const float gyro_body_dps[3],
                 const float accel_body_g[3], float dt);
/* Roll / pitch straight from the accelerometer (for comparison). */
void AHRS_AccelAngles(const float accel_body_g[3],
                      float *roll_deg, float *pitch_deg);
/* Vertical acceleration (m/s^2, positive UP), gravity removed. */
float AHRS_GetVerticalAccel(const AHRS_t *ahrs, const float accel_body_g[3]);

/* -------- Altitude estimator (baro + accel complementary) -------- */
typedef struct
{
    float altitude_m;
    float velocity_mps;
    float baro_altitude_m;
    PT1_Filter_t baro_lpf;
    uint8_t initialized;
} AltEstimator_t;

void Alt_Init(AltEstimator_t *alt);
void Alt_Predict(AltEstimator_t *alt, float vertical_accel_mps2, float dt);
void Alt_Correct(AltEstimator_t *alt, float baro_altitude_m, float dt_baro);

#endif

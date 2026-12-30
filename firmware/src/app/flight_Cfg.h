#ifndef FLIGHT_CFG_H
#define FLIGHT_CFG_H

#define FLIGHT_IMU_POLL_US          1000UL
#define FLIGHT_IMU_TIMEOUT_US      20000UL
#define FLIGHT_RADIO_POLL_MS           5U
#define FLIGHT_BMP_POLL_MS            10U
#define FLIGHT_BMP_STALE_MS          200U
#define FLIGHT_PREVIEW_STEP_MS        10U
#define FLIGHT_GYRO_LPF_HZ          80.0f
#define FLIGHT_START_MAX_TILT_DEG   20.0f

/* References for DRY-RUN only. None of these are flight-tested parameters. */
#define FLIGHT_PREVIEW_HEIGHT_M      0.8f
#define FLIGHT_PREVIEW_CLIMB_MPS     0.25f
#define FLIGHT_PREVIEW_DESCEND_MPS   0.15f
#define FLIGHT_PREVIEW_COLLECTIVE  300.0f

/* Quad X: M1 front-right, M2 front-left, M3 rear-right, M4 rear-left. */
#define FLIGHT_MOTOR_CW               (1)
#define FLIGHT_MOTOR_CCW             (-1)
#define FLIGHT_M1_DIR                FLIGHT_MOTOR_CCW
#define FLIGHT_M2_DIR                FLIGHT_MOTOR_CW
#define FLIGHT_M3_DIR                FLIGHT_MOTOR_CW
#define FLIGHT_M4_DIR                FLIGHT_MOTOR_CCW

#define FLIGHT_IDLE_THROTTLE         30.0f
#define FLIGHT_ANGLE_KP               4.0f
#define FLIGHT_MAX_RATE_DPS         200.0f
#define FLIGHT_RATE_RP_KP             0.50f
#define FLIGHT_RATE_RP_KI             1.50f
#define FLIGHT_RATE_RP_KD             0.008f
#define FLIGHT_RATE_RP_I_LIMIT      100.0f
#define FLIGHT_RATE_RP_OUT_LIMIT    300.0f
#define FLIGHT_RATE_Y_KP              1.00f
#define FLIGHT_RATE_Y_KI              1.50f
#define FLIGHT_RATE_Y_KD              0.0f
#define FLIGHT_RATE_Y_I_LIMIT       100.0f
#define FLIGHT_RATE_Y_OUT_LIMIT     200.0f
#define FLIGHT_D_LPF_HZ              40.0f

#endif

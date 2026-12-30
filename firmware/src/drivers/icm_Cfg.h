#ifndef ICM_CFG_H
#define ICM_CFG_H

/* ---------------- ICM-20602 register map (datasheet DS-000176) ---------- */
#define ICM_REG_SELF_TEST_X_ACCEL 0x0DU
#define ICM_REG_SELF_TEST_Y_ACCEL 0x0EU
#define ICM_REG_SELF_TEST_Z_ACCEL 0x0FU
#define ICM_REG_SMPLRT_DIV     0x19U
#define ICM_REG_CONFIG         0x1AU
#define ICM_REG_GYRO_CONFIG    0x1BU
#define ICM_REG_ACCEL_CONFIG   0x1CU
#define ICM_REG_ACCEL_CONFIG2  0x1DU
#define ICM_REG_FIFO_EN        0x23U
#define ICM_REG_INT_PIN_CFG    0x37U
#define ICM_REG_INT_ENABLE     0x38U
#define ICM_REG_INT_STATUS     0x3AU
#define ICM_REG_ACCEL_XOUT_H   0x3BU
#define ICM_REG_GYRO_ZOUT_L    0x48U
#define ICM_REG_SELF_TEST_X_GYRO 0x50U
#define ICM_REG_SELF_TEST_Y_GYRO 0x51U
#define ICM_REG_SELF_TEST_Z_GYRO 0x52U
#define ICM_REG_SIGNAL_PATH_RESET 0x68U
#define ICM_REG_USER_CTRL      0x6AU
#define ICM_REG_PWR_MGMT_1     0x6BU
#define ICM_REG_PWR_MGMT_2     0x6CU
#define ICM_REG_I2C_IF         0x70U
#define ICM_REG_FIFO_COUNTH    0x72U
#define ICM_REG_FIFO_R_W       0x74U
#define ICM_REG_WHO_AM_I       0x75U

#define ICM_WHO_AM_I_VALUE      0x12U
#define ICM_OUTPUT_DATA_BYTES   14U
#define ICM_FIFO_PACKET_BYTES   14U   /* accel(6) + temp(2) + gyro(6) */
#define ICM_FIFO_SIZE_BYTES     1008U

/* 1 = also accept register-compatible parts (MPU-6500 0x70, ICM-20608 0xAF,
 *     ICM-20689 0x98, ICM-20600 0x11, ICM-20601 0xAC) with a warning. */
#define ICM_ACCEPT_COMPATIBLE_IDS 1
/* 1 = continue with ANY id except 0x00/0xFF (diagnostics: lets the other
 *     tests show whether an unknown chip behaves like an ICM-20602).
 *     FLIGHT mode still refuses to ARM with an unknown id. */
#define ICM_ALLOW_UNKNOWN_ID      1

#define ICM_TEMP_SENSITIVITY    326.8f
#define ICM_TEMP_OFFSET_C       25.0f

/* ---------------- Default configuration (used by ICM_Init) -------------- */
/* +/-8 g, +/-2000 dps: du dai cho UAV (rung + quay nhanh khong bi bao hoa). */
#define ICM_DEFAULT_ACCEL_FS    ICM_ACCEL_FS_8G
#define ICM_DEFAULT_GYRO_FS     ICM_GYRO_FS_2000DPS
/* DLPF_CFG: 0=250Hz 1=176Hz 2=92Hz 3=41Hz 4=20Hz 5=10Hz 6=5Hz */
#define ICM_DEFAULT_GYRO_DLPF   2U
/* A_DLPF_CFG: 0=218Hz 2=99Hz 3=44.8Hz 4=21.2Hz 5=10.2Hz 6=5.1Hz */
#define ICM_DEFAULT_ACCEL_DLPF  3U
/* Output rate = 1 kHz / (1 + div)  ->  1 = 500 Hz */
#define ICM_DEFAULT_SAMPLE_DIV  1U

/* ---------------- Self-test / calibration limits ------------------------ */
#define ICM_SELFTEST_SAMPLES        200U
#define ICM_ST_GYRO_MIN_RATIO       0.5f
#define ICM_ST_ACCEL_MIN_RATIO      0.5f
#define ICM_ST_ACCEL_MAX_RATIO      1.5f
#define ICM_ST_GYRO_MIN_ABS_DPS     60.0f    /* when OTP code = 0 */
#define ICM_ST_ACCEL_MIN_ABS_G      0.225f
#define ICM_ST_ACCEL_MAX_ABS_G      0.675f
#define ICM_ST_GYRO_MAX_OFFSET_DPS  20.0f

#define ICM_GYRO_CAL_MAX_STD_DPS    0.6f     /* board must be still */
#define ICM_GYRO_CAL_MAX_BIAS_DPS   20.0f
#define ICM_ACCEL_CAL_MAX_STD_G     0.03f
#define ICM_ACCEL_CAL_MAX_TILT_TAN  0.0875f  /* tan(5 deg), board must be level */

/* Accel trim (g, chip axes) applied at ICM_Init. Run 'l' (level calibration)
 * in SENSOR_TEST mode and copy the printed values here to keep them. */
#define ICM_ACCEL_BIAS_X_G          0.0f
#define ICM_ACCEL_BIAS_Y_G          0.0f
#define ICM_ACCEL_BIAS_Z_G          0.0f

#endif

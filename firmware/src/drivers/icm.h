#ifndef ICM_H
#define ICM_H

#include <stdint.h>

typedef enum
{
    ICM_OK = 0,
    ICM_ERR_BUS,
    ICM_ERR_ID,
    ICM_ERR_NOT_INITIALIZED,
    ICM_ERR_ARGUMENT,
    ICM_ERR_SELFTEST,
    ICM_ERR_MOTION,
    ICM_ERR_TIMEOUT,
    ICM_ERR_NO_DATA
} ICM_Status_t;

typedef enum
{
    ICM_ACCEL_FS_2G = 0,
    ICM_ACCEL_FS_4G,
    ICM_ACCEL_FS_8G,
    ICM_ACCEL_FS_16G
} ICM_AccelFs_t;

typedef enum
{
    ICM_GYRO_FS_250DPS = 0,
    ICM_GYRO_FS_500DPS,
    ICM_GYRO_FS_1000DPS,
    ICM_GYRO_FS_2000DPS
} ICM_GyroFs_t;

typedef struct
{
    ICM_AccelFs_t accel_fs;
    ICM_GyroFs_t gyro_fs;
    uint8_t gyro_dlpf;     /* CONFIG.DLPF_CFG        0..6 */
    uint8_t accel_dlpf;    /* ACCEL_CONFIG2.A_DLPF   0..6 */
    uint8_t sample_div;    /* rate = 1 kHz / (1 + div)    */
} ICM_Config_t;

typedef struct
{
    int16_t accel_raw[3];
    int16_t temperature_raw;
    int16_t gyro_raw[3];
    float accel_g[3];      /* scaled, accel bias removed */
    float temperature_c;
    float gyro_dps[3];     /* scaled, gyro bias removed  */
} ICM_Data_t;

typedef struct
{
    float gyro_response_dps[3];   /* ST_on - ST_off              */
    float gyro_ratio[3];          /* response / factory OTP      */
    float gyro_offset_dps[3];     /* zero-rate offset (ST off)   */
    float accel_response_g[3];
    float accel_ratio[3];
    uint8_t gyro_otp[3];
    uint8_t accel_otp[3];
    uint8_t gyro_pass;
    uint8_t accel_pass;
} ICM_SelfTestResult_t;

typedef struct
{
    float mean[3];         /* dps (gyro) or g (accel)     */
    float std_dev[3];
    float bias[3];         /* bias that was applied       */
} ICM_CalResult_t;

ICM_Status_t ICM_Init(void);
ICM_Status_t ICM_Configure(const ICM_Config_t *config);
void ICM_GetConfig(ICM_Config_t *config);
ICM_Status_t ICM_Read(ICM_Data_t *data);
/* Nonblocking: ICM_ERR_NO_DATA if the sensor has not produced a new sample. */
ICM_Status_t ICM_ReadFresh(ICM_Data_t *data);
uint8_t ICM_GetWhoAmI(void);
uint8_t ICM_IsExactId(void);
uint8_t ICM_IsKnownId(void);      /* ICM-20602 or a listed compatible part */

float ICM_GetAccelRangeG(void);
float ICM_GetGyroRangeDps(void);
float ICM_GetSampleRateHz(void);

/* Low-level register access (exposed for the test program). */
ICM_Status_t ICM_ReadRegister(uint8_t reg, uint8_t *value);
ICM_Status_t ICM_WriteRegister(uint8_t reg, uint8_t value);

/* Data-ready interrupt on INT pin (PB1). Latched until INT_STATUS is read. */
ICM_Status_t ICM_EnableDataReadyInt(uint8_t enable);
ICM_Status_t ICM_ReadIntStatus(uint8_t *status);
uint8_t ICM_IntPinIsHigh(void);

ICM_Status_t ICM_SelfTest(ICM_SelfTestResult_t *result);
ICM_Status_t ICM_CalibrateGyro(uint16_t samples, ICM_CalResult_t *result);
ICM_Status_t ICM_CalibrateAccelLevel(uint16_t samples,
                                     ICM_CalResult_t *result);
void ICM_SetGyroBias(const float bias_dps[3]);
void ICM_SetAccelBias(const float bias_g[3]);
void ICM_GetGyroBias(float bias_dps[3]);
void ICM_GetAccelBias(float bias_g[3]);

/* FIFO (accel + temp + gyro, 14 byte packets). */
ICM_Status_t ICM_FifoEnable(uint8_t enable);
ICM_Status_t ICM_FifoReset(void);
ICM_Status_t ICM_FifoGetCount(uint16_t *count);
ICM_Status_t ICM_FifoReadPacket(ICM_Data_t *data);

const char *ICM_StatusString(ICM_Status_t status);

#endif

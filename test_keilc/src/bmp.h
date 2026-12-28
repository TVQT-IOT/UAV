#ifndef BMP_H
#define BMP_H

#include <stdint.h>

typedef enum
{
    BMP_OK = 0,
    BMP_ERR_BUS,
    BMP_ERR_ID,
    BMP_ERR_SENSOR,
    BMP_ERR_CALIBRATION,
    BMP_ERR_NOT_INITIALIZED,
    BMP_ERR_ARGUMENT,
    BMP_ERR_DATA,
    BMP_ERR_TIMEOUT,
    BMP_ERR_CONFIG
} BMP_Status_t;

typedef enum
{
    BMP_OSR_X1 = 0,
    BMP_OSR_X2,
    BMP_OSR_X4,
    BMP_OSR_X8,
    BMP_OSR_X16,
    BMP_OSR_X32
} BMP_Osr_t;

/* ODR = 200 Hz / 2^code */
typedef enum
{
    BMP_ODR_200HZ = 0,
    BMP_ODR_100HZ,
    BMP_ODR_50HZ,
    BMP_ODR_25HZ,
    BMP_ODR_12P5HZ,
    BMP_ODR_6P25HZ
} BMP_Odr_t;

typedef enum
{
    BMP_IIR_OFF = 0,
    BMP_IIR_COEF_1,
    BMP_IIR_COEF_3,
    BMP_IIR_COEF_7,
    BMP_IIR_COEF_15,
    BMP_IIR_COEF_31,
    BMP_IIR_COEF_63,
    BMP_IIR_COEF_127
} BMP_Iir_t;

typedef enum
{
    BMP_MODE_SLEEP = 0,
    BMP_MODE_FORCED = 1,
    BMP_MODE_NORMAL = 3
} BMP_Mode_t;

typedef struct
{
    BMP_Osr_t osr_p;
    BMP_Osr_t osr_t;
    BMP_Odr_t odr;
    BMP_Iir_t iir;
} BMP_Config_t;

typedef struct
{
    uint32_t pressure_raw;
    uint32_t temperature_raw;
    float pressure_pa;
    float temperature_c;
    float altitude_m;          /* relative to sea-level pressure setting */
} BMP_Data_t;

/* Raw NVM trimming coefficients (datasheet names). */
typedef struct
{
    uint16_t t1;
    uint16_t t2;
    int8_t   t3;
    int16_t  p1;
    int16_t  p2;
    int8_t   p3;
    int8_t   p4;
    uint16_t p5;
    uint16_t p6;
    int8_t   p7;
    int8_t   p8;
    int16_t  p9;
    int8_t   p10;
    int8_t   p11;
} BMP_Calibration_t;

BMP_Status_t BMP_Init(void);
BMP_Status_t BMP_SoftReset(void);
BMP_Status_t BMP_Configure(const BMP_Config_t *config, BMP_Mode_t mode);
void BMP_GetConfig(BMP_Config_t *config);
BMP_Status_t BMP_Read(BMP_Data_t *data);                /* normal mode */
BMP_Status_t BMP_ReadForced(BMP_Data_t *data);          /* one shot    */
uint8_t BMP_SetSeaLevelPressure(float pressure_pa);
float BMP_GetSeaLevelPressure(void);
float BMP_PressureToAltitude(float pressure_pa, float reference_pa);
void BMP_Compensate(uint32_t raw_pressure, uint32_t raw_temperature,
                    float *pressure_pa, float *temperature_c);

uint8_t BMP_GetChipId(void);
void BMP_GetCalibration(BMP_Calibration_t *calibration);
float BMP_GetMeasurementTimeMs(void);
float BMP_GetOdrHz(void);

BMP_Status_t BMP_ReadRegister(uint8_t reg, uint8_t *value);
BMP_Status_t BMP_WriteRegister(uint8_t reg, uint8_t value);
BMP_Status_t BMP_ReadErrorReg(uint8_t *error_flags);
BMP_Status_t BMP_ReadStatus(uint8_t *status);
BMP_Status_t BMP_ReadEvent(uint8_t *event);
BMP_Status_t BMP_ReadSensorTime(uint32_t *sensor_time);

/* Data-ready interrupt on INT pin (PB10). Latched, cleared by INT_STATUS. */
BMP_Status_t BMP_EnableDataReadyInt(uint8_t enable);
BMP_Status_t BMP_ReadIntStatus(uint8_t *status);
uint8_t BMP_IntPinIsHigh(void);

/* FIFO: pressure + temperature frames (7 bytes each). */
BMP_Status_t BMP_FifoEnable(uint8_t enable);
BMP_Status_t BMP_FifoFlush(void);
BMP_Status_t BMP_FifoGetLength(uint16_t *length);
BMP_Status_t BMP_FifoRead(uint8_t *buffer, uint16_t length);

const char *BMP_StatusString(BMP_Status_t status);

#endif

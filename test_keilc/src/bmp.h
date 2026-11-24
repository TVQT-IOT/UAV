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
    BMP_ERR_DATA
} BMP_Status_t;

typedef struct
{
    uint32_t pressure_raw;
    uint32_t temperature_raw;
    float pressure_pa;
    float temperature_c;
    float altitude_m;
} BMP_Data_t;

BMP_Status_t BMP_Init(void);
BMP_Status_t BMP_Read(BMP_Data_t *data);
uint8_t BMP_SetSeaLevelPressure(float pressure_pa);

#endif

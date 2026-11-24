#ifndef ICM_H
#define ICM_H

#include <stdint.h>

typedef enum
{
    ICM_OK = 0,
    ICM_ERR_BUS,
    ICM_ERR_ID,
    ICM_ERR_NOT_INITIALIZED,
    ICM_ERR_ARGUMENT
} ICM_Status_t;

typedef struct
{
    int16_t accel_raw[3];
    int16_t temperature_raw;
    int16_t gyro_raw[3];
    float accel_g[3];
    float temperature_c;
    float gyro_dps[3];
} ICM_Data_t;

ICM_Status_t ICM_Init(void);
ICM_Status_t ICM_Read(ICM_Data_t *data);
uint8_t ICM_GetWhoAmI(void);

#endif

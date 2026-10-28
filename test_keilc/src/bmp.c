#include "bmp.h"

#include <math.h>

#include "bmp_Cfg.h"
#include "board.h"
#include "spi_bus.h"

typedef struct
{
    uint16_t t1;
    uint16_t t2;
    int8_t t3;
    uint16_t p1;
    uint16_t p2;
    int8_t p3;
    int8_t p4;
    uint16_t p5;
    uint16_t p6;
    int8_t p7;
    int8_t p8;
    int16_t p9;
    int8_t p10;
    int8_t p11;
} BMP_Calibration_t;

static BMP_Calibration_t bmp_calibration;
static uint8_t bmp_initialized;
static float bmp_sea_level_pressure_pa = BMP_DEFAULT_SEA_LEVEL_PRESSURE_PA;
static float bmp_temperature_linear;

static uint16_t BMP_U16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}


static int16_t BMP_S16(const uint8_t *data)
{
    return (int16_t)BMP_U16(data);
}

static uint8_t BMP_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t received;
    uint8_t index;
    uint8_t success = 1U;

    SPIBus_Select(SPI_BUS_DEVICE_BMP);
    if (SPIBus_Transfer((uint8_t)(reg | 0x80U), &received) == 0U)
    {
        success = 0U;
    }
    else if (SPIBus_Transfer(0xFFU, &received) == 0U)
    {
        success = 0U;
    }
    else
    {
        for (index = 0U; index < length; index++)
        {
            if (SPIBus_Transfer(0xFFU, &data[index]) == 0U)
            {
                success = 0U;
                break;
            }
        }
    }
    SPIBus_Deselect(SPI_BUS_DEVICE_BMP);

    return success;
}

static uint8_t BMP_WriteRegister(uint8_t reg, uint8_t value)
{
    uint8_t received;
    uint8_t success = 1U;

    SPIBus_Select(SPI_BUS_DEVICE_BMP);
    if ((SPIBus_Transfer((uint8_t)(reg & 0x7FU), &received) == 0U) ||
        (SPIBus_Transfer(value, &received) == 0U))
    {
        success = 0U;
    }
    SPIBus_Deselect(SPI_BUS_DEVICE_BMP);

    return success;
}

static void BMP_LoadCalibration(const uint8_t *raw)
{
    bmp_calibration.t1 = BMP_U16(&raw[0]);
    bmp_calibration.t2 = BMP_U16(&raw[2]);
    bmp_calibration.t3 = (int8_t)raw[4];
    bmp_calibration.p1 = BMP_U16(&raw[5]);
    bmp_calibration.p2 = BMP_U16(&raw[7]);
    bmp_calibration.p3 = (int8_t)raw[9];
    bmp_calibration.p4 = (int8_t)raw[10];
    bmp_calibration.p5 = BMP_U16(&raw[11]);
    bmp_calibration.p6 = BMP_U16(&raw[13]);
    bmp_calibration.p7 = (int8_t)raw[15];
    bmp_calibration.p8 = (int8_t)raw[16];
    bmp_calibration.p9 = BMP_S16(&raw[17]);
    bmp_calibration.p10 = (int8_t)raw[19];
    bmp_calibration.p11 = (int8_t)raw[20];
}

static uint8_t BMP_CalibrationIsValid(void)
{
    return (uint8_t)((bmp_calibration.t1 != 0U) &&
                     (bmp_calibration.t2 != 0U) &&
                     (bmp_calibration.p1 != 0U) &&
                     (bmp_calibration.p2 != 0U));
}

static float BMP_CompensateTemperature(uint32_t raw_temperature)
{
    float partial1;
    float partial2;
    float partial3;

    partial1 = (float)raw_temperature -
               ((float)bmp_calibration.t1 / 256.0f);
    partial2 = partial1 * ((float)bmp_calibration.t2 / 1073741824.0f);
    partial3 = partial1 * partial1 *
               ((float)bmp_calibration.t3 / 281474976710656.0f);
    bmp_temperature_linear = partial2 + partial3;

    return bmp_temperature_linear;
}

static float BMP_CompensatePressure(uint32_t raw_pressure)
{
    float temperature = bmp_temperature_linear;
    float temperature_squared = temperature * temperature;
    float temperature_cubed = temperature_squared * temperature;
    float pressure = (float)raw_pressure;
    float pressure_squared = pressure * pressure;
    float pressure_cubed = pressure_squared * pressure;
    float p1;
    float p2;
    float p3;
    float p4;
    float p5;
    float p6;
    float p7;
    float p8;
    float p9;
    float p10;
    float p11;
    float offset;
    float sensitivity;

    p1 = ((float)bmp_calibration.p1 - 16384.0f) / 1048576.0f;
    p2 = ((float)bmp_calibration.p2 - 16384.0f) / 536870912.0f;
    p3 = (float)bmp_calibration.p3 / 4294967296.0f;
    p4 = (float)bmp_calibration.p4 / 137438953472.0f;
    p5 = (float)bmp_calibration.p5 * 8.0f;
    p6 = (float)bmp_calibration.p6 / 64.0f;
    p7 = (float)bmp_calibration.p7 / 256.0f;
    p8 = (float)bmp_calibration.p8 / 32768.0f;
    p9 = (float)bmp_calibration.p9 / 281474976710656.0f;
    p10 = (float)bmp_calibration.p10 / 281474976710656.0f;
    p11 = (float)bmp_calibration.p11 / 36893488147419103232.0f;

    offset = p5 + (p6 * temperature) +
             (p7 * temperature_squared) + (p8 * temperature_cubed);
    sensitivity = p1 + (p2 * temperature) +
                  (p3 * temperature_squared) + (p4 * temperature_cubed);

    return offset + (pressure * sensitivity) +
           (p9 * pressure_squared) + (p10 * pressure_cubed) +
           (p11 * pressure_cubed * pressure);
}

BMP_Status_t BMP_Init(void)
{
    uint8_t chip_id;
    uint8_t raw_calibration[BMP_CALIB_DATA_BYTES];

    bmp_initialized = 0U;
    SPIBus_Init();

    if (BMP_WriteRegister(BMP_REG_CMD, 0xB6U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    Board_DelayMs(5U);

    if (BMP_ReadRegisters(BMP_REG_CHIP_ID, &chip_id, 1U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    if (chip_id != BMP_CHIP_ID_VALUE)
    {
        return BMP_ERR_ID;
    }

    if (BMP_ReadRegisters(BMP_REG_CALIB_DATA,
                          raw_calibration,
                          BMP_CALIB_DATA_BYTES) == 0U)
    {
        return BMP_ERR_BUS;
    }
    BMP_LoadCalibration(raw_calibration);
    if (BMP_CalibrationIsValid() == 0U)
    {
        return BMP_ERR_CALIBRATION;
    }

    if ((BMP_WriteRegister(BMP_REG_OSR, 0x12U) == 0U) ||
        (BMP_WriteRegister(BMP_REG_ODR, 0x03U) == 0U) ||
        (BMP_WriteRegister(BMP_REG_CONFIG, 0x04U) == 0U) ||
        (BMP_WriteRegister(BMP_REG_PWR_CTRL, 0x33U) == 0U))
    {
        return BMP_ERR_BUS;
    }

    Board_DelayMs(10U);
    bmp_initialized = 1U;
    return BMP_OK;
}

BMP_Status_t BMP_Read(BMP_Data_t *data)
{
    uint8_t raw_data[BMP_DATA_BYTES];
    uint8_t status;
    uint32_t raw_pressure;
    uint32_t raw_temperature;

    if (data == 0)
    {
        return BMP_ERR_ARGUMENT;
    }
    if (bmp_initialized == 0U)
    {
        return BMP_ERR_NOT_INITIALIZED;
    }

    if (BMP_ReadRegisters(BMP_REG_STATUS, &status, 1U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    if ((status & 0x60U) != 0x60U)
    {
        return BMP_ERR_DATA;
    }
    if (BMP_ReadRegisters(BMP_REG_DATA, raw_data, BMP_DATA_BYTES) == 0U)
    {
        return BMP_ERR_BUS;
    }

    raw_pressure = (uint32_t)raw_data[0] |
                   ((uint32_t)raw_data[1] << 8) |
                   ((uint32_t)raw_data[2] << 16);
    raw_temperature = (uint32_t)raw_data[3] |
                      ((uint32_t)raw_data[4] << 8) |
                      ((uint32_t)raw_data[5] << 16);

    data->pressure_raw = raw_pressure;
    data->temperature_raw = raw_temperature;
    data->temperature_c = BMP_CompensateTemperature(raw_temperature);
    data->pressure_pa = BMP_CompensatePressure(raw_pressure);
    if ((data->pressure_pa < 30000.0f) || (data->pressure_pa > 120000.0f))
    {
        return BMP_ERR_DATA;
    }

    data->altitude_m = 44330.0f *
        (1.0f - powf(data->pressure_pa / bmp_sea_level_pressure_pa,
                     0.19029496f));

    return BMP_OK;
}

uint8_t BMP_SetSeaLevelPressure(float pressure_pa)
{
    if ((pressure_pa < 80000.0f) || (pressure_pa > 120000.0f))
    {
        return 0U;
    }

    bmp_sea_level_pressure_pa = pressure_pa;
    return 1U;
}

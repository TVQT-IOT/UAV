#include "bmp.h"

#include <math.h>

#include "bmp_Cfg.h"
#include "board.h"
#include "spi_bus.h"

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

static BMP_Calibration_t bmp_calibration;
static uint8_t bmp_initialized;
static float bmp_sea_level_pressure_pa = BMP_DEFAULT_SEA_LEVEL_PRESSURE_PA;
static int64_t bmp_temperature_linear;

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
    /* BMP388 requires address byte + 1 dummy byte in SPI read mode */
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
    bmp_calibration.t1  = BMP_U16(&raw[0]);
    bmp_calibration.t2  = BMP_U16(&raw[2]);
    bmp_calibration.t3  = (int8_t)raw[4];
    bmp_calibration.p1  = BMP_S16(&raw[5]);
    bmp_calibration.p2  = BMP_S16(&raw[7]);
    bmp_calibration.p3  = (int8_t)raw[9];
    bmp_calibration.p4  = (int8_t)raw[10];
    bmp_calibration.p5  = BMP_U16(&raw[11]);
    bmp_calibration.p6  = BMP_U16(&raw[13]);
    bmp_calibration.p7  = (int8_t)raw[15];
    bmp_calibration.p8  = (int8_t)raw[16];
    bmp_calibration.p9  = BMP_S16(&raw[17]);
    bmp_calibration.p10 = (int8_t)raw[19];
    bmp_calibration.p11 = (int8_t)raw[20];
}

static uint8_t BMP_CalibrationIsValid(void)
{
    return (uint8_t)((bmp_calibration.t1 != 0U) &&
                     (bmp_calibration.t2 != 0U) &&
                     (bmp_calibration.p1 != 0) &&
                     (bmp_calibration.p2 != 0));
}

static float BMP_CompensateTemperature(uint32_t raw_temperature)
{
    uint64_t partial1;
    uint64_t partial2;
    uint64_t partial3;
    int64_t partial4;
    int64_t partial5;

    partial1 = (uint64_t)(raw_temperature -
                          (256U * (uint64_t)bmp_calibration.t1));
    partial2 = (uint64_t)bmp_calibration.t2 * partial1;
    partial3 = partial1 * partial1;
    partial4 = (int64_t)partial3 * (int64_t)bmp_calibration.t3;
    partial5 = (int64_t)((int64_t)(partial2 * 262144U) + partial4);
    bmp_temperature_linear = partial5 / 4294967296LL;

    return (float)((bmp_temperature_linear * 25LL) / 16384LL) / 100.0f;
}

static float BMP_CompensatePressure(uint32_t raw_pressure)
{
    int64_t partial1;
    int64_t partial2;
    int64_t partial3;
    int64_t partial4;
    int64_t partial5;
    int64_t partial6;
    int64_t offset;
    int64_t sensitivity;
    uint64_t compensated_pressure;

    partial1 = bmp_temperature_linear * bmp_temperature_linear;
    partial2 = partial1 / 64;
    partial3 = (partial2 * bmp_temperature_linear) / 256;
    partial4 = ((int64_t)bmp_calibration.p8 * partial3) / 32;
    partial5 = ((int64_t)bmp_calibration.p7 * partial1) * 16;
    partial6 = ((int64_t)bmp_calibration.p6 * bmp_temperature_linear) *
               4194304;
    offset = ((int64_t)bmp_calibration.p5 * 140737488355328LL) +
             partial4 + partial5 + partial6;

    partial2 = ((int64_t)bmp_calibration.p4 * partial3) / 32;
    partial4 = ((int64_t)bmp_calibration.p3 * partial1) * 4;
    partial5 = ((int64_t)bmp_calibration.p2 - 16384) *
               bmp_temperature_linear * 2097152;
    sensitivity = (((int64_t)bmp_calibration.p1 - 16384) *
                   70368744177664LL) +
                  partial2 + partial4 + partial5;

    partial1 = (sensitivity / 16777216) * (int64_t)raw_pressure;
    partial2 = (int64_t)bmp_calibration.p10 * bmp_temperature_linear;
    partial3 = partial2 + (65536LL * bmp_calibration.p9);
    partial4 = (partial3 * (int64_t)raw_pressure) / 8192;
    partial5 = ((int64_t)raw_pressure * (partial4 / 10)) / 512;
    partial5 *= 10;

    partial6 = (int64_t)((uint64_t)raw_pressure * raw_pressure);
    partial2 = ((int64_t)bmp_calibration.p11 * partial6) / 65536;
    partial3 = (partial2 * (int64_t)raw_pressure) / 128;
    partial4 = (offset / 4) + partial1 + partial5 + partial3;
    compensated_pressure =
        ((uint64_t)partial4 * 25U) / 1099511627776ULL;

    return (float)((double)compensated_pressure / 100.0);
}

BMP_Status_t BMP_Init(void)
{
    uint8_t chip_id;
    uint8_t sensor_error;
    uint8_t raw_calibration[BMP_CALIB_DATA_BYTES];

    bmp_initialized = 0U;
    SPIBus_Init();

    if (BMP_ReadRegisters(BMP_REG_CHIP_ID, &chip_id, 1U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    if (chip_id != BMP_CHIP_ID_VALUE)
    {
        return BMP_ERR_ID;
    }

    /* Soft-reset BMP388 */
    if (BMP_WriteRegister(BMP_REG_CMD, 0xB6U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    Board_DelayMs(10U);

    if (BMP_ReadRegisters(BMP_REG_ERR, &sensor_error, 1U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    if ((sensor_error & 0x07U) != 0U)
    {
        return BMP_ERR_SENSOR;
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

    /* OSR: press x4, temp x2 (0x0A) | ODR: 25 Hz (0x03) | IIR coeff 3 (0x04) | Normal mode (0x33) */
    if ((BMP_WriteRegister(BMP_REG_OSR, 0x0AU) == 0U) ||
        (BMP_WriteRegister(BMP_REG_ODR, 0x03U) == 0U) ||
        (BMP_WriteRegister(BMP_REG_CONFIG, 0x04U) == 0U) ||
        (BMP_WriteRegister(BMP_REG_PWR_CTRL, 0x33U) == 0U))
    {
        return BMP_ERR_BUS;
    }

    Board_DelayMs(20U);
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

#include "icm.h"

#include "board.h"
#include "icm_Cfg.h"
#include "spi_bus.h"

static uint8_t icm_initialized;

static uint8_t ICM_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t received;
    uint8_t index;
    uint8_t success = 1U;

    SPIBus_Select(SPI_BUS_DEVICE_ICM);
    if (SPIBus_Transfer((uint8_t)(reg | 0x80U), &received) == 0U)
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
    SPIBus_Deselect(SPI_BUS_DEVICE_ICM);

    return success;
}

static uint8_t ICM_WriteRegister(uint8_t reg, uint8_t value)
{
    uint8_t received;
    uint8_t success = 1U;

    SPIBus_Select(SPI_BUS_DEVICE_ICM);
    if ((SPIBus_Transfer((uint8_t)(reg & 0x7FU), &received) == 0U) ||
        (SPIBus_Transfer(value, &received) == 0U))
    {
        success = 0U;
    }
    SPIBus_Deselect(SPI_BUS_DEVICE_ICM);

    return success;
}

static int16_t ICM_MakeSigned16(uint8_t high_byte, uint8_t low_byte)
{
    return (int16_t)(((uint16_t)high_byte << 8) | (uint16_t)low_byte);
}

ICM_Status_t ICM_Init(void)
{
    uint8_t device_id;

    icm_initialized = 0U;
    SPIBus_Init();

    if (ICM_WriteRegister(ICM_REG_PWR_MGMT_1, 0x80U) == 0U)
    {
        return ICM_ERR_BUS;
    }
    Board_DelayMs(100U);

    if (ICM_WriteRegister(ICM_REG_PWR_MGMT_1, 0x01U) == 0U)
    {
        return ICM_ERR_BUS;
    }
    Board_DelayMs(10U);

    if (ICM_ReadRegisters(ICM_REG_WHO_AM_I, &device_id, 1U) == 0U)
    {
        return ICM_ERR_BUS;
    }
    if (device_id != ICM_WHO_AM_I_VALUE)
    {
        return ICM_ERR_ID;
    }

    if ((ICM_WriteRegister(ICM_REG_USER_CTRL, 0x10U) == 0U) ||
        (ICM_WriteRegister(ICM_REG_CONFIG, 0x03U) == 0U) ||
        (ICM_WriteRegister(ICM_REG_SMPLRT_DIV, 0x04U) == 0U) ||
        (ICM_WriteRegister(ICM_REG_GYRO_CONFIG, 0x00U) == 0U) ||
        (ICM_WriteRegister(ICM_REG_ACCEL_CONFIG, 0x00U) == 0U) ||
        (ICM_WriteRegister(ICM_REG_ACCEL_CONFIG2, 0x03U) == 0U))
    {
        return ICM_ERR_BUS;
    }

    icm_initialized = 1U;
    return ICM_OK;
}


ICM_Status_t ICM_Read(ICM_Data_t *data)
{
    uint8_t buffer[ICM_OUTPUT_DATA_BYTES];
    uint8_t index;

    if (data == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    if (icm_initialized == 0U)
    {
        return ICM_ERR_NOT_INITIALIZED;
    }
    if (ICM_ReadRegisters(ICM_REG_ACCEL_XOUT_H,
                          buffer,
                          ICM_OUTPUT_DATA_BYTES) == 0U)
    {
        return ICM_ERR_BUS;
    }

    for (index = 0U; index < 3U; index++)
    {
        data->accel_raw[index] =
            ICM_MakeSigned16(buffer[index * 2U], buffer[index * 2U + 1U]);
        data->accel_g[index] = (float)data->accel_raw[index] / 16384.0f;
    }

    data->temperature_raw = ICM_MakeSigned16(buffer[6], buffer[7]);
    data->temperature_c =
        ((float)data->temperature_raw / 326.8f) + 25.0f;

    for (index = 0U; index < 3U; index++)
    {
        data->gyro_raw[index] =
            ICM_MakeSigned16(buffer[8U + index * 2U],
                             buffer[9U + index * 2U]);
        data->gyro_dps[index] = (float)data->gyro_raw[index] / 131.0f;
    }

    return ICM_OK;
}

#include "icm.h"

#include <math.h>

#include "board.h"
#include "icm_Cfg.h"
#include "spi_bus.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

#define ICM_INT_GPIO_PORT   GPIOB
#define ICM_INT_GPIO_PIN    GPIO_Pin_1       /* PB1 / INT_IMU */

#define ICM_INT_PIN_CFG_VALUE 0x20U   /* active high, push-pull, latched,
                                         cleared by reading INT_STATUS */
#define ICM_INT_DATA_RDY      0x01U

static uint8_t icm_initialized;
static uint8_t icm_who_am_i;
static ICM_Config_t icm_config;
static float icm_accel_scale = 1.0f / 4096.0f;   /* g per LSB   */
static float icm_gyro_scale = 1.0f / 16.4f;      /* dps per LSB */
static float icm_gyro_bias[3];
static float icm_accel_bias[3];

/* -------------------------------------------------------------------------- */
/* Bus helpers                                                                */
/* -------------------------------------------------------------------------- */

static uint8_t ICM_IsFastRegister(uint8_t reg)
{
    /* Sensor data + interrupt status may be read at up to 10 MHz.
     * Every other register is limited to 1 MHz. */
    return (uint8_t)((reg >= ICM_REG_INT_STATUS) &&
                     (reg <= ICM_REG_GYRO_ZOUT_L));
}

static uint8_t ICM_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t received;
    uint8_t index;
    uint8_t success = 1U;

    SPIBus_SetSpeed((ICM_IsFastRegister(reg) != 0U) ?
                    SPI_BUS_SPEED_FAST : SPI_BUS_SPEED_SLOW);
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

static uint8_t ICM_WriteRegisterRaw(uint8_t reg, uint8_t value)
{
    uint8_t received;
    uint8_t success = 1U;

    SPIBus_SetSpeed(SPI_BUS_SPEED_SLOW);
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

static void ICM_UpdateScales(void)
{
    icm_accel_scale = 1.0f / (16384.0f / (float)(1U << icm_config.accel_fs));
    icm_gyro_scale = 1.0f / (131.072f / (float)(1U << icm_config.gyro_fs));
}

static void ICM_ConvertBuffer(const uint8_t *buffer, ICM_Data_t *data)
{
    uint8_t axis;

    for (axis = 0U; axis < 3U; axis++)
    {
        data->accel_raw[axis] =
            ICM_MakeSigned16(buffer[axis * 2U], buffer[axis * 2U + 1U]);
        data->accel_g[axis] =
            ((float)data->accel_raw[axis] * icm_accel_scale) -
            icm_accel_bias[axis];

        data->gyro_raw[axis] =
            ICM_MakeSigned16(buffer[8U + axis * 2U], buffer[9U + axis * 2U]);
        data->gyro_dps[axis] =
            ((float)data->gyro_raw[axis] * icm_gyro_scale) -
            icm_gyro_bias[axis];
    }

    data->temperature_raw = ICM_MakeSigned16(buffer[6], buffer[7]);
    data->temperature_c =
        ((float)data->temperature_raw / ICM_TEMP_SENSITIVITY) +
        ICM_TEMP_OFFSET_C;
}

static uint8_t ICM_IdIsKnown(uint8_t id)
{
    if (id == ICM_WHO_AM_I_VALUE)
    {
        return 1U;
    }
#if ICM_ACCEPT_COMPATIBLE_IDS
    if ((id == 0x70U) || (id == 0xAFU) || (id == 0x98U) ||
        (id == 0x11U) || (id == 0xACU))
    {
        return 1U;
    }
#endif
    return 0U;
}

static uint8_t ICM_IdIsAccepted(uint8_t id)
{
#if ICM_ALLOW_UNKNOWN_ID
    return (uint8_t)((id != 0x00U) && (id != 0xFFU));
#else
    return ICM_IdIsKnown(id);
#endif
}

/* Wait for a new sample (DATA_RDY in INT_STATUS). Returns 0 on timeout. */
static uint8_t ICM_WaitDataReady(uint32_t timeout_us)
{
    uint32_t start = Board_GetMicros();
    uint8_t status;

    do
    {
        if ((ICM_ReadRegisters(ICM_REG_INT_STATUS, &status, 1U) != 0U) &&
            (status != 0xFFU) && ((status & ICM_INT_DATA_RDY) != 0U))
        {
            return 1U;
        }
    }
    while ((uint32_t)(Board_GetMicros() - start) < timeout_us);

    return 0U;
}

static uint8_t ICM_ReadRawSample(int16_t accel[3], int16_t gyro[3])
{
    uint8_t buffer[ICM_OUTPUT_DATA_BYTES];
    uint8_t axis;

    if (ICM_ReadRegisters(ICM_REG_ACCEL_XOUT_H, buffer,
                          ICM_OUTPUT_DATA_BYTES) == 0U)
    {
        return 0U;
    }
    for (axis = 0U; axis < 3U; axis++)
    {
        accel[axis] = ICM_MakeSigned16(buffer[axis * 2U],
                                       buffer[axis * 2U + 1U]);
        gyro[axis] = ICM_MakeSigned16(buffer[8U + axis * 2U],
                                      buffer[9U + axis * 2U]);
    }
    return 1U;
}

/* Average N samples (one per data-ready) of raw accel and gyro. */
static uint8_t ICM_AverageRaw(uint16_t samples,
                              float accel_mean[3], float gyro_mean[3])
{
    int32_t accel_sum[3] = {0, 0, 0};
    int32_t gyro_sum[3] = {0, 0, 0};
    int16_t accel[3];
    int16_t gyro[3];
    uint16_t count;
    uint8_t axis;

    for (count = 0U; count < samples; count++)
    {
        if ((ICM_WaitDataReady(5000U) == 0U) ||
            (ICM_ReadRawSample(accel, gyro) == 0U))
        {
            return 0U;
        }
        for (axis = 0U; axis < 3U; axis++)
        {
            accel_sum[axis] += accel[axis];
            gyro_sum[axis] += gyro[axis];
        }
    }

    for (axis = 0U; axis < 3U; axis++)
    {
        accel_mean[axis] = (float)accel_sum[axis] / (float)samples;
        gyro_mean[axis] = (float)gyro_sum[axis] / (float)samples;
    }
    return 1U;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

ICM_Status_t ICM_Init(void)
{
    GPIO_InitTypeDef gpio;
    ICM_Config_t config;
    uint8_t device_id = 0U;

    icm_initialized = 0U;
    icm_who_am_i = 0U;
    SPIBus_Init();

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin = ICM_INT_GPIO_PIN;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode = GPIO_Mode_IPD;      /* unconnected INT reads LOW */
    GPIO_Init(ICM_INT_GPIO_PORT, &gpio);

    /* Device reset (all registers to default), then disable I2C. */
    if (ICM_WriteRegisterRaw(ICM_REG_PWR_MGMT_1, 0x80U) == 0U)
    {
        return ICM_ERR_BUS;
    }
    Board_DelayMs(100U);
    if (ICM_WriteRegisterRaw(ICM_REG_I2C_IF, 0x40U) == 0U)
    {
        return ICM_ERR_BUS;
    }

    if (ICM_ReadRegisters(ICM_REG_WHO_AM_I, &device_id, 1U) == 0U)
    {
        return ICM_ERR_BUS;
    }
    icm_who_am_i = device_id;
    if (ICM_IdIsAccepted(device_id) == 0U)
    {
        return ICM_ERR_ID;
    }

    /* Wake up, PLL clock, all axes on, signal paths reset. */
    if ((ICM_WriteRegisterRaw(ICM_REG_PWR_MGMT_1, 0x01U) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_PWR_MGMT_2, 0x00U) == 0U))
    {
        return ICM_ERR_BUS;
    }
    Board_DelayMs(10U);

    if ((ICM_WriteRegisterRaw(ICM_REG_SIGNAL_PATH_RESET, 0x03U) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_USER_CTRL, 0x00U) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_FIFO_EN, 0x00U) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_INT_PIN_CFG,
                              ICM_INT_PIN_CFG_VALUE) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_INT_ENABLE, ICM_INT_DATA_RDY) == 0U))
    {
        return ICM_ERR_BUS;
    }

    icm_gyro_bias[0] = 0.0f;
    icm_gyro_bias[1] = 0.0f;
    icm_gyro_bias[2] = 0.0f;
    icm_accel_bias[0] = ICM_ACCEL_BIAS_X_G;
    icm_accel_bias[1] = ICM_ACCEL_BIAS_Y_G;
    icm_accel_bias[2] = ICM_ACCEL_BIAS_Z_G;

    config.accel_fs = ICM_DEFAULT_ACCEL_FS;
    config.gyro_fs = ICM_DEFAULT_GYRO_FS;
    config.gyro_dlpf = ICM_DEFAULT_GYRO_DLPF;
    config.accel_dlpf = ICM_DEFAULT_ACCEL_DLPF;
    config.sample_div = ICM_DEFAULT_SAMPLE_DIV;
    icm_initialized = 1U;
    if (ICM_Configure(&config) != ICM_OK)
    {
        icm_initialized = 0U;
        return ICM_ERR_BUS;
    }

    Board_DelayMs(50U);       /* gyro start-up time (~35 ms) */
    return ICM_OK;
}

ICM_Status_t ICM_Configure(const ICM_Config_t *config)
{
    if (config == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    if (icm_initialized == 0U)
    {
        return ICM_ERR_NOT_INITIALIZED;
    }
    if ((config->accel_fs > ICM_ACCEL_FS_16G) ||
        (config->gyro_fs > ICM_GYRO_FS_2000DPS) ||
        (config->gyro_dlpf > 6U) || (config->accel_dlpf > 6U))
    {
        return ICM_ERR_ARGUMENT;
    }

    if ((ICM_WriteRegisterRaw(ICM_REG_SMPLRT_DIV, config->sample_div) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_CONFIG, config->gyro_dlpf) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_GYRO_CONFIG,
                              (uint8_t)(config->gyro_fs << 3)) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_ACCEL_CONFIG,
                              (uint8_t)(config->accel_fs << 3)) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_ACCEL_CONFIG2,
                              config->accel_dlpf) == 0U))
    {
        return ICM_ERR_BUS;
    }

    icm_config = *config;
    ICM_UpdateScales();
    return ICM_OK;
}

void ICM_GetConfig(ICM_Config_t *config)
{
    if (config != 0)
    {
        *config = icm_config;
    }
}

uint8_t ICM_GetWhoAmI(void)
{
    return icm_who_am_i;
}

uint8_t ICM_IsKnownId(void)
{
    return ICM_IdIsKnown(icm_who_am_i);
}

uint8_t ICM_IsExactId(void)
{
    return (uint8_t)(icm_who_am_i == ICM_WHO_AM_I_VALUE);
}

float ICM_GetAccelRangeG(void)
{
    return (float)(2U << icm_config.accel_fs);
}

float ICM_GetGyroRangeDps(void)
{
    return (float)(250U << icm_config.gyro_fs);
}

float ICM_GetSampleRateHz(void)
{
    return 1000.0f / (1.0f + (float)icm_config.sample_div);
}

ICM_Status_t ICM_Read(ICM_Data_t *data)
{
    uint8_t buffer[ICM_OUTPUT_DATA_BYTES];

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

    ICM_ConvertBuffer(buffer, data);
    return ICM_OK;
}

ICM_Status_t ICM_ReadFresh(ICM_Data_t *data)
{
    uint8_t buffer[1U + ICM_OUTPUT_DATA_BYTES];

    if (data == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    if (icm_initialized == 0U)
    {
        return ICM_ERR_NOT_INITIALIZED;
    }
    /* INT_STATUS is immediately followed by the sample registers. Read both
     * in one burst; INT_STATUS is read-to-clear in our configuration. */
    if ((ICM_ReadRegisters(ICM_REG_INT_STATUS, buffer, sizeof(buffer)) == 0U) ||
        (buffer[0] == 0xFFU))
    {
        return ICM_ERR_BUS;
    }
    if ((buffer[0] & ICM_INT_DATA_RDY) == 0U)
    {
        return ICM_ERR_NO_DATA;
    }
    ICM_ConvertBuffer(&buffer[1], data);
    return ICM_OK;
}

ICM_Status_t ICM_ReadRegister(uint8_t reg, uint8_t *value)
{
    if (value == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    return (ICM_ReadRegisters(reg, value, 1U) != 0U) ? ICM_OK : ICM_ERR_BUS;
}

ICM_Status_t ICM_WriteRegister(uint8_t reg, uint8_t value)
{
    return (ICM_WriteRegisterRaw(reg, value) != 0U) ? ICM_OK : ICM_ERR_BUS;
}

ICM_Status_t ICM_EnableDataReadyInt(uint8_t enable)
{
    if (icm_initialized == 0U)
    {
        return ICM_ERR_NOT_INITIALIZED;
    }
    if ((ICM_WriteRegisterRaw(ICM_REG_INT_PIN_CFG,
                              ICM_INT_PIN_CFG_VALUE) == 0U) ||
        (ICM_WriteRegisterRaw(ICM_REG_INT_ENABLE,
                              (enable != 0U) ? ICM_INT_DATA_RDY : 0U) == 0U))
    {
        return ICM_ERR_BUS;
    }
    return ICM_OK;
}

ICM_Status_t ICM_ReadIntStatus(uint8_t *status)
{
    if (status == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    return (ICM_ReadRegisters(ICM_REG_INT_STATUS, status, 1U) != 0U) ?
        ICM_OK : ICM_ERR_BUS;
}

uint8_t ICM_IntPinIsHigh(void)
{
    return (uint8_t)(GPIO_ReadInputDataBit(ICM_INT_GPIO_PORT,
                                           ICM_INT_GPIO_PIN) == Bit_SET);
}

/*
 * Factory self-test (InvenSense procedure for ICM-20602 / MPU-6500 family):
 *   +/-250 dps, +/-2 g, 1 kHz, DLPF 92/99 Hz, average 200 samples with
 *   self-test off and on.  STR = ST_on - ST_off is compared with the factory
 *   trim  OTP = 2620 * 1.01^(code - 1)  [LSB].
 */
ICM_Status_t ICM_SelfTest(ICM_SelfTestResult_t *result)
{
    ICM_Config_t saved = icm_config;
    float accel_off[3];
    float gyro_off[3];
    float accel_on[3];
    float gyro_on[3];
    uint8_t otp_accel[3];
    uint8_t otp_gyro[3];
    uint8_t axis;
    uint8_t ok;

    if (result == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    if (icm_initialized == 0U)
    {
        return ICM_ERR_NOT_INITIALIZED;
    }

    ok = (uint8_t)((ICM_WriteRegisterRaw(ICM_REG_SMPLRT_DIV, 0x00U) != 0U) &&
                   (ICM_WriteRegisterRaw(ICM_REG_CONFIG, 0x02U) != 0U) &&
                   (ICM_WriteRegisterRaw(ICM_REG_GYRO_CONFIG, 0x00U) != 0U) &&
                   (ICM_WriteRegisterRaw(ICM_REG_ACCEL_CONFIG2, 0x02U) != 0U) &&
                   (ICM_WriteRegisterRaw(ICM_REG_ACCEL_CONFIG, 0x00U) != 0U));
    Board_DelayMs(100U);
    ok = (uint8_t)(ok &&
                   ICM_AverageRaw(ICM_SELFTEST_SAMPLES, accel_off, gyro_off));

    /* Enable self-test on all axes. */
    ok = (uint8_t)(ok &&
                   (ICM_WriteRegisterRaw(ICM_REG_GYRO_CONFIG, 0xE0U) != 0U) &&
                   (ICM_WriteRegisterRaw(ICM_REG_ACCEL_CONFIG, 0xE0U) != 0U));
    Board_DelayMs(50U);
    ok = (uint8_t)(ok &&
                   ICM_AverageRaw(ICM_SELFTEST_SAMPLES, accel_on, gyro_on));

    (void)ICM_WriteRegisterRaw(ICM_REG_GYRO_CONFIG, 0x00U);
    (void)ICM_WriteRegisterRaw(ICM_REG_ACCEL_CONFIG, 0x00U);
    Board_DelayMs(50U);

    ok = (uint8_t)(ok &&
                   ICM_ReadRegisters(ICM_REG_SELF_TEST_X_ACCEL, otp_accel, 3U) &&
                   ICM_ReadRegisters(ICM_REG_SELF_TEST_X_GYRO, otp_gyro, 3U));

    (void)ICM_Configure(&saved);
    Board_DelayMs(20U);

    if (ok == 0U)
    {
        return ICM_ERR_BUS;
    }

    result->gyro_pass = 1U;
    result->accel_pass = 1U;
    for (axis = 0U; axis < 3U; axis++)
    {
        float gyro_str = gyro_on[axis] - gyro_off[axis];       /* LSB */
        float accel_str = accel_on[axis] - accel_off[axis];    /* LSB */

        result->gyro_otp[axis] = otp_gyro[axis];
        result->accel_otp[axis] = otp_accel[axis];
        result->gyro_response_dps[axis] = gyro_str / 131.072f;
        result->accel_response_g[axis] = accel_str / 16384.0f;
        result->gyro_offset_dps[axis] = gyro_off[axis] / 131.072f;

        if (otp_gyro[axis] != 0U)
        {
            float otp = 2620.0f * powf(1.01f, (float)otp_gyro[axis] - 1.0f);
            result->gyro_ratio[axis] = gyro_str / otp;
            if (result->gyro_ratio[axis] <= ICM_ST_GYRO_MIN_RATIO)
            {
                result->gyro_pass = 0U;
            }
        }
        else
        {
            result->gyro_ratio[axis] = 0.0f;
            if (fabsf(result->gyro_response_dps[axis]) <
                ICM_ST_GYRO_MIN_ABS_DPS)
            {
                result->gyro_pass = 0U;
            }
        }
        if (fabsf(result->gyro_offset_dps[axis]) > ICM_ST_GYRO_MAX_OFFSET_DPS)
        {
            result->gyro_pass = 0U;
        }

        if (otp_accel[axis] != 0U)
        {
            float otp = 2620.0f * powf(1.01f, (float)otp_accel[axis] - 1.0f);
            result->accel_ratio[axis] = accel_str / otp;
            if ((result->accel_ratio[axis] <= ICM_ST_ACCEL_MIN_RATIO) ||
                (result->accel_ratio[axis] >= ICM_ST_ACCEL_MAX_RATIO))
            {
                result->accel_pass = 0U;
            }
        }
        else
        {
            float magnitude = fabsf(result->accel_response_g[axis]);

            result->accel_ratio[axis] = 0.0f;
            if ((magnitude < ICM_ST_ACCEL_MIN_ABS_G) ||
                (magnitude > ICM_ST_ACCEL_MAX_ABS_G))
            {
                result->accel_pass = 0U;
            }
        }
    }

    return ((result->gyro_pass != 0U) && (result->accel_pass != 0U)) ?
        ICM_OK : ICM_ERR_SELFTEST;
}

/* Collect N samples (scaled, no bias) and compute mean / standard deviation. */
static ICM_Status_t ICM_CollectStats(uint16_t samples, uint8_t use_gyro,
                                     ICM_CalResult_t *result)
{
    double sum[3] = {0.0, 0.0, 0.0};
    double sum_sq[3] = {0.0, 0.0, 0.0};
    int16_t accel[3];
    int16_t gyro[3];
    uint16_t count;
    uint8_t axis;

    if ((result == 0) || (samples < 10U))
    {
        return ICM_ERR_ARGUMENT;
    }
    if (icm_initialized == 0U)
    {
        return ICM_ERR_NOT_INITIALIZED;
    }

    for (count = 0U; count < samples; count++)
    {
        if (ICM_WaitDataReady(5000U) == 0U)
        {
            return ICM_ERR_TIMEOUT;
        }
        if (ICM_ReadRawSample(accel, gyro) == 0U)
        {
            return ICM_ERR_BUS;
        }
        for (axis = 0U; axis < 3U; axis++)
        {
            double value = (use_gyro != 0U) ?
                (double)((float)gyro[axis] * icm_gyro_scale) :
                (double)((float)accel[axis] * icm_accel_scale);
            sum[axis] += value;
            sum_sq[axis] += value * value;
        }
    }

    for (axis = 0U; axis < 3U; axis++)
    {
        double mean = sum[axis] / (double)samples;
        double variance = (sum_sq[axis] / (double)samples) - (mean * mean);

        result->mean[axis] = (float)mean;
        result->std_dev[axis] = (variance > 0.0) ? (float)sqrt(variance) : 0.0f;
    }
    return ICM_OK;
}

ICM_Status_t ICM_CalibrateGyro(uint16_t samples, ICM_CalResult_t *result)
{
    ICM_Status_t status = ICM_CollectStats(samples, 1U, result);
    uint8_t axis;

    if (status != ICM_OK)
    {
        return status;
    }
    for (axis = 0U; axis < 3U; axis++)
    {
        if ((result->std_dev[axis] > ICM_GYRO_CAL_MAX_STD_DPS) ||
            (fabsf(result->mean[axis]) > ICM_GYRO_CAL_MAX_BIAS_DPS))
        {
            return ICM_ERR_MOTION;
        }
    }
    for (axis = 0U; axis < 3U; axis++)
    {
        result->bias[axis] = result->mean[axis];
    }
    ICM_SetGyroBias(result->bias);
    return ICM_OK;
}

/* Board must lie level with the sensor Z axis vertical (up or down). */
ICM_Status_t ICM_CalibrateAccelLevel(uint16_t samples,
                                     ICM_CalResult_t *result)
{
    ICM_Status_t status = ICM_CollectStats(samples, 0U, result);
    float z_abs;
    float horizontal_limit;
    float horizontal_sq;
    uint8_t axis;

    if (status != ICM_OK)
    {
        return status;
    }
    for (axis = 0U; axis < 3U; axis++)
    {
        if (result->std_dev[axis] > ICM_ACCEL_CAL_MAX_STD_G)
        {
            return ICM_ERR_MOTION;
        }
    }
    z_abs = fabsf(result->mean[2]);
    horizontal_limit = z_abs * ICM_ACCEL_CAL_MAX_TILT_TAN;
    horizontal_sq = result->mean[0] * result->mean[0] +
                    result->mean[1] * result->mean[1];
    if (!(z_abs >= 0.8f && z_abs <= 1.2f &&
          horizontal_sq <= horizontal_limit * horizontal_limit))
    {
        return ICM_ERR_ARGUMENT;          /* not level and near 1 g */
    }

    result->bias[0] = result->mean[0];
    result->bias[1] = result->mean[1];
    result->bias[2] = result->mean[2] - ((result->mean[2] > 0.0f) ? 1.0f : -1.0f);
    ICM_SetAccelBias(result->bias);
    return ICM_OK;
}

void ICM_SetGyroBias(const float bias_dps[3])
{
    uint8_t axis;

    for (axis = 0U; axis < 3U; axis++)
    {
        icm_gyro_bias[axis] = (bias_dps != 0) ? bias_dps[axis] : 0.0f;
    }
}

void ICM_SetAccelBias(const float bias_g[3])
{
    uint8_t axis;

    for (axis = 0U; axis < 3U; axis++)
    {
        icm_accel_bias[axis] = (bias_g != 0) ? bias_g[axis] : 0.0f;
    }
}

void ICM_GetGyroBias(float bias_dps[3])
{
    uint8_t axis;

    for (axis = 0U; axis < 3U; axis++)
    {
        bias_dps[axis] = icm_gyro_bias[axis];
    }
}

void ICM_GetAccelBias(float bias_g[3])
{
    uint8_t axis;

    for (axis = 0U; axis < 3U; axis++)
    {
        bias_g[axis] = icm_accel_bias[axis];
    }
}

ICM_Status_t ICM_FifoEnable(uint8_t enable)
{
    uint8_t ok;

    if (icm_initialized == 0U)
    {
        return ICM_ERR_NOT_INITIALIZED;
    }

    if (enable != 0U)
    {
        ok = (uint8_t)((ICM_WriteRegisterRaw(ICM_REG_FIFO_EN, 0x00U) != 0U) &&
                       (ICM_WriteRegisterRaw(ICM_REG_USER_CTRL, 0x04U) != 0U));
        Board_DelayMs(1U);
        ok = (uint8_t)(ok &&
                       (ICM_WriteRegisterRaw(ICM_REG_USER_CTRL, 0x40U) != 0U) &&
                       (ICM_WriteRegisterRaw(ICM_REG_FIFO_EN, 0x18U) != 0U));
    }
    else
    {
        ok = (uint8_t)((ICM_WriteRegisterRaw(ICM_REG_FIFO_EN, 0x00U) != 0U) &&
                       (ICM_WriteRegisterRaw(ICM_REG_USER_CTRL, 0x04U) != 0U));
        Board_DelayMs(1U);
        ok = (uint8_t)(ok &&
                       (ICM_WriteRegisterRaw(ICM_REG_USER_CTRL, 0x00U) != 0U));
    }
    return (ok != 0U) ? ICM_OK : ICM_ERR_BUS;
}

ICM_Status_t ICM_FifoReset(void)
{
    uint8_t user_ctrl;

    if (ICM_ReadRegisters(ICM_REG_USER_CTRL, &user_ctrl, 1U) == 0U)
    {
        return ICM_ERR_BUS;
    }
    return (ICM_WriteRegisterRaw(ICM_REG_USER_CTRL,
                                 (uint8_t)(user_ctrl | 0x04U)) != 0U) ?
        ICM_OK : ICM_ERR_BUS;
}

ICM_Status_t ICM_FifoGetCount(uint16_t *count)
{
    uint8_t buffer[2];

    if (count == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    if (ICM_ReadRegisters(ICM_REG_FIFO_COUNTH, buffer, 2U) == 0U)
    {
        return ICM_ERR_BUS;
    }
    *count = (uint16_t)(((uint16_t)(buffer[0] & 0x1FU) << 8) | buffer[1]);
    return ICM_OK;
}

ICM_Status_t ICM_FifoReadPacket(ICM_Data_t *data)
{
    uint8_t buffer[ICM_FIFO_PACKET_BYTES];

    if (data == 0)
    {
        return ICM_ERR_ARGUMENT;
    }
    if (ICM_ReadRegisters(ICM_REG_FIFO_R_W, buffer,
                          ICM_FIFO_PACKET_BYTES) == 0U)
    {
        return ICM_ERR_BUS;
    }
    ICM_ConvertBuffer(buffer, data);
    return ICM_OK;
}

const char *ICM_StatusString(ICM_Status_t status)
{
    switch (status)
    {
        case ICM_OK:                  return "OK";
        case ICM_ERR_BUS:             return "ERR_BUS (SPI timeout)";
        case ICM_ERR_ID:              return "ERR_ID (WHO_AM_I sai)";
        case ICM_ERR_NOT_INITIALIZED: return "ERR_NOT_INITIALIZED";
        case ICM_ERR_ARGUMENT:        return "ERR_ARGUMENT";
        case ICM_ERR_SELFTEST:        return "ERR_SELFTEST";
        case ICM_ERR_MOTION:          return "ERR_MOTION (board dang rung/di chuyen)";
        case ICM_ERR_TIMEOUT:         return "ERR_TIMEOUT";
        case ICM_ERR_NO_DATA:         return "ERR_NO_DATA";
        default:                      return "ERR_UNKNOWN";
    }
}

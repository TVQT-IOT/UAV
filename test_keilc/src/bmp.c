#include "bmp.h"

#include <math.h>

#include "bmp_Cfg.h"
#include "board.h"
#include "spi_bus.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

#define BMP_INT_GPIO_PORT   GPIOB
#define BMP_INT_GPIO_PIN    GPIO_Pin_10      /* PB10 / INT_BARO */

/* Floating point trimming coefficients (datasheet section 9.1). */
typedef struct
{
    double t1;
    double t2;
    double t3;
    double p1;
    double p2;
    double p3;
    double p4;
    double p5;
    double p6;
    double p7;
    double p8;
    double p9;
    double p10;
    double p11;
} BMP_CalibrationFloat_t;

static BMP_Calibration_t bmp_calibration;
static BMP_CalibrationFloat_t bmp_par;
static BMP_Config_t bmp_config;
static uint8_t bmp_initialized;
static uint8_t bmp_chip_id;
static float bmp_sea_level_pressure_pa = BMP_DEFAULT_SEA_LEVEL_PRESSURE_PA;

/* -------------------------------------------------------------------------- */
/* Bus helpers                                                                */
/* -------------------------------------------------------------------------- */

static uint16_t BMP_U16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int16_t BMP_S16(const uint8_t *data)
{
    return (int16_t)BMP_U16(data);
}

static uint32_t BMP_U24(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16);
}

static uint8_t BMP_ReadRegisters(uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t received;
    uint16_t index;
    uint8_t success = 1U;

    SPIBus_SetSpeed(SPI_BUS_SPEED_FAST);
    SPIBus_Select(SPI_BUS_DEVICE_BMP);
    /* SPI read: address byte (bit7 = 1) + one dummy byte, then data. */
    if ((SPIBus_Transfer((uint8_t)(reg | 0x80U), &received) == 0U) ||
        (SPIBus_Transfer(0xFFU, &received) == 0U))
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

static uint8_t BMP_WriteRegisterRaw(uint8_t reg, uint8_t value)
{
    uint8_t received;
    uint8_t success = 1U;

    SPIBus_SetSpeed(SPI_BUS_SPEED_FAST);
    SPIBus_Select(SPI_BUS_DEVICE_BMP);
    if ((SPIBus_Transfer((uint8_t)(reg & 0x7FU), &received) == 0U) ||
        (SPIBus_Transfer(value, &received) == 0U))
    {
        success = 0U;
    }
    SPIBus_Deselect(SPI_BUS_DEVICE_BMP);

    return success;
}

static uint8_t BMP_IsKnownChipId(uint8_t id)
{
    return (uint8_t)((id == BMP_CHIP_ID_VALUE) || (id == BMP390_CHIP_ID_VALUE));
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

    bmp_par.t1  = ldexp((double)bmp_calibration.t1, 8);
    bmp_par.t2  = ldexp((double)bmp_calibration.t2, -30);
    bmp_par.t3  = ldexp((double)bmp_calibration.t3, -48);
    bmp_par.p1  = ldexp((double)bmp_calibration.p1 - 16384.0, -20);
    bmp_par.p2  = ldexp((double)bmp_calibration.p2 - 16384.0, -29);
    bmp_par.p3  = ldexp((double)bmp_calibration.p3, -32);
    bmp_par.p4  = ldexp((double)bmp_calibration.p4, -37);
    bmp_par.p5  = ldexp((double)bmp_calibration.p5, 3);
    bmp_par.p6  = ldexp((double)bmp_calibration.p6, -6);
    bmp_par.p7  = ldexp((double)bmp_calibration.p7, -8);
    bmp_par.p8  = ldexp((double)bmp_calibration.p8, -15);
    bmp_par.p9  = ldexp((double)bmp_calibration.p9, -48);
    bmp_par.p10 = ldexp((double)bmp_calibration.p10, -48);
    bmp_par.p11 = ldexp((double)bmp_calibration.p11, -65);
}

static uint8_t BMP_CalibrationIsValid(const uint8_t *raw)
{
    uint8_t index;
    uint8_t all_zero = 1U;
    uint8_t all_ones = 1U;

    for (index = 0U; index < BMP_CALIB_DATA_BYTES; index++)
    {
        if (raw[index] != 0x00U)
        {
            all_zero = 0U;
        }
        if (raw[index] != 0xFFU)
        {
            all_ones = 0U;
        }
    }
    return (uint8_t)((all_zero == 0U) && (all_ones == 0U) &&
                     (bmp_calibration.t1 != 0U) &&
                     (bmp_calibration.t2 != 0U) &&
                     (bmp_calibration.p5 != 0U));
}

static float BMP_OsrFactor(BMP_Osr_t osr)
{
    return (float)(1U << (uint8_t)osr);
}

static uint8_t BMP_ReadRawData(uint32_t *raw_pressure, uint32_t *raw_temperature)
{
    uint8_t raw_data[BMP_DATA_BYTES];

    if (BMP_ReadRegisters(BMP_REG_DATA, raw_data, BMP_DATA_BYTES) == 0U)
    {
        return 0U;
    }
    *raw_pressure = BMP_U24(&raw_data[0]);
    *raw_temperature = BMP_U24(&raw_data[3]);
    return 1U;
}

static BMP_Status_t BMP_FillData(uint32_t raw_pressure,
                                 uint32_t raw_temperature,
                                 BMP_Data_t *data)
{
    data->pressure_raw = raw_pressure;
    data->temperature_raw = raw_temperature;
    BMP_Compensate(raw_pressure, raw_temperature,
                   &data->pressure_pa, &data->temperature_c);

    if ((data->pressure_pa < 30000.0f) || (data->pressure_pa > 125000.0f) ||
        (data->temperature_c < -40.0f) || (data->temperature_c > 85.0f))
    {
        return BMP_ERR_DATA;
    }

    data->altitude_m = BMP_PressureToAltitude(data->pressure_pa,
                                              bmp_sea_level_pressure_pa);
    return BMP_OK;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

BMP_Status_t BMP_SoftReset(void)
{
    uint8_t status = 0U;
    uint8_t error_flags;
    uint8_t chip_id;
    uint32_t start = Board_GetTick();

    /* Wait until the command decoder is ready. */
    do
    {
        if (BMP_ReadRegisters(BMP_REG_STATUS, &status, 1U) == 0U)
        {
            return BMP_ERR_BUS;
        }
    }
    while (((status & BMP_STATUS_CMD_RDY) == 0U) &&
           ((uint32_t)(Board_GetTick() - start) < 20U));

    if ((status & BMP_STATUS_CMD_RDY) == 0U)
    {
        return BMP_ERR_TIMEOUT;
    }
    if (BMP_WriteRegisterRaw(BMP_REG_CMD, BMP_CMD_SOFT_RESET) == 0U)
    {
        return BMP_ERR_BUS;
    }
    Board_DelayMs(10U);

    /* Dummy read keeps/re-latches the SPI interface after reset. */
    (void)BMP_ReadRegisters(BMP_REG_CHIP_ID, &chip_id, 1U);

    if (BMP_ReadRegisters(BMP_REG_ERR, &error_flags, 1U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    if ((error_flags & (BMP_ERR_FATAL | BMP_ERR_CMD)) != 0U)
    {
        return BMP_ERR_SENSOR;
    }

    return BMP_OK;
}

BMP_Status_t BMP_Init(void)
{
    GPIO_InitTypeDef gpio;
    BMP_Config_t config;
    BMP_Status_t status;
    uint8_t chip_id = 0U;
    uint8_t raw_calibration[BMP_CALIB_DATA_BYTES];

    bmp_initialized = 0U;
    bmp_chip_id = 0U;
    SPIBus_Init();

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin = BMP_INT_GPIO_PIN;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode = GPIO_Mode_IPD;      /* unconnected INT reads LOW */
    GPIO_Init(BMP_INT_GPIO_PORT, &gpio);

    /* First access after power-up may be ignored (I2C -> SPI switch). */
    (void)BMP_ReadRegisters(BMP_REG_CHIP_ID, &chip_id, 1U);
    if (BMP_ReadRegisters(BMP_REG_CHIP_ID, &chip_id, 1U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    bmp_chip_id = chip_id;
    if (BMP_IsKnownChipId(chip_id) == 0U)
    {
        return BMP_ERR_ID;
    }

    status = BMP_SoftReset();
    if (status != BMP_OK)
    {
        return status;
    }

    if (BMP_ReadRegisters(BMP_REG_CALIB_DATA,
                          raw_calibration,
                          BMP_CALIB_DATA_BYTES) == 0U)
    {
        return BMP_ERR_BUS;
    }
    BMP_LoadCalibration(raw_calibration);
    if (BMP_CalibrationIsValid(raw_calibration) == 0U)
    {
        return BMP_ERR_CALIBRATION;
    }

    if (BMP_WriteRegisterRaw(BMP_REG_INT_CTRL, BMP_INT_CTRL_DRDY) == 0U)
    {
        return BMP_ERR_BUS;
    }

    bmp_initialized = 1U;
    config.osr_p = BMP_DEFAULT_OSR_P;
    config.osr_t = BMP_DEFAULT_OSR_T;
    config.odr = BMP_DEFAULT_ODR;
    config.iir = BMP_DEFAULT_IIR;
    status = BMP_Configure(&config, BMP_MODE_NORMAL);
    if (status != BMP_OK)
    {
        bmp_initialized = 0U;
        return status;
    }

    Board_DelayMs(50U);      /* first conversion */
    return BMP_OK;
}

BMP_Status_t BMP_Configure(const BMP_Config_t *config, BMP_Mode_t mode)
{
    uint8_t error_flags;
    uint8_t osr;

    if (config == 0)
    {
        return BMP_ERR_ARGUMENT;
    }
    if (bmp_initialized == 0U)
    {
        return BMP_ERR_NOT_INITIALIZED;
    }
    if ((config->osr_p > BMP_OSR_X32) || (config->osr_t > BMP_OSR_X32) ||
        (config->odr > BMP_ODR_6P25HZ) || (config->iir > BMP_IIR_COEF_127))
    {
        return BMP_ERR_ARGUMENT;
    }

    bmp_config = *config;
    if ((mode == BMP_MODE_NORMAL) &&
        (BMP_GetMeasurementTimeMs() >= (1000.0f / BMP_GetOdrHz())))
    {
        return BMP_ERR_CONFIG;    /* OSR too high for this ODR */
    }

    osr = (uint8_t)(((uint8_t)config->osr_t << 3) | (uint8_t)config->osr_p);
    if ((BMP_WriteRegisterRaw(BMP_REG_PWR_CTRL, 0x03U) == 0U) ||   /* sleep */
        (BMP_WriteRegisterRaw(BMP_REG_OSR, osr) == 0U) ||
        (BMP_WriteRegisterRaw(BMP_REG_ODR, (uint8_t)config->odr) == 0U) ||
        (BMP_WriteRegisterRaw(BMP_REG_CONFIG,
                              (uint8_t)((uint8_t)config->iir << 1)) == 0U))
    {
        return BMP_ERR_BUS;
    }
    if (mode != BMP_MODE_SLEEP)
    {
        if (BMP_WriteRegisterRaw(BMP_REG_PWR_CTRL,
                                 (uint8_t)(0x03U | ((uint8_t)mode << 4))) == 0U)
        {
            return BMP_ERR_BUS;
        }
    }

    Board_DelayMs(2U);
    if (BMP_ReadRegisters(BMP_REG_ERR, &error_flags, 1U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    if ((error_flags & BMP_ERR_CONF) != 0U)
    {
        return BMP_ERR_CONFIG;
    }
    return BMP_OK;
}

void BMP_GetConfig(BMP_Config_t *config)
{
    if (config != 0)
    {
        *config = bmp_config;
    }
}

BMP_Status_t BMP_Read(BMP_Data_t *data)
{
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
    if ((status & (BMP_STATUS_DRDY_PRESS | BMP_STATUS_DRDY_TEMP)) !=
        (BMP_STATUS_DRDY_PRESS | BMP_STATUS_DRDY_TEMP))
    {
        return BMP_ERR_DATA;          /* no new sample yet */
    }
    if (BMP_ReadRawData(&raw_pressure, &raw_temperature) == 0U)
    {
        return BMP_ERR_BUS;
    }

    return BMP_FillData(raw_pressure, raw_temperature, data);
}

BMP_Status_t BMP_ReadForced(BMP_Data_t *data)
{
    uint8_t status = 0U;
    uint32_t raw_pressure;
    uint32_t raw_temperature;
    uint32_t start;
    uint32_t timeout_ms;

    if (data == 0)
    {
        return BMP_ERR_ARGUMENT;
    }
    if (bmp_initialized == 0U)
    {
        return BMP_ERR_NOT_INITIALIZED;
    }

    /* Clear stale data-ready flags, then trigger one conversion. */
    (void)BMP_ReadRawData(&raw_pressure, &raw_temperature);
    if (BMP_WriteRegisterRaw(BMP_REG_PWR_CTRL,
                             (uint8_t)(0x03U | (BMP_MODE_FORCED << 4))) == 0U)
    {
        return BMP_ERR_BUS;
    }
    /* The sensor returns to sleep mode after the conversion. */

    timeout_ms = (uint32_t)(BMP_GetMeasurementTimeMs() * 2.0f) + 10U;
    start = Board_GetTick();
    do
    {
        if (BMP_ReadRegisters(BMP_REG_STATUS, &status, 1U) == 0U)
        {
            return BMP_ERR_BUS;
        }
        if ((status & (BMP_STATUS_DRDY_PRESS | BMP_STATUS_DRDY_TEMP)) ==
            (BMP_STATUS_DRDY_PRESS | BMP_STATUS_DRDY_TEMP))
        {
            break;
        }
    }
    while ((uint32_t)(Board_GetTick() - start) < timeout_ms);

    if ((status & (BMP_STATUS_DRDY_PRESS | BMP_STATUS_DRDY_TEMP)) !=
        (BMP_STATUS_DRDY_PRESS | BMP_STATUS_DRDY_TEMP))
    {
        return BMP_ERR_TIMEOUT;
    }
    if (BMP_ReadRawData(&raw_pressure, &raw_temperature) == 0U)
    {
        return BMP_ERR_BUS;
    }
    return BMP_FillData(raw_pressure, raw_temperature, data);
}

/* Datasheet section 9.2 / 9.3 (floating point). */
void BMP_Compensate(uint32_t raw_pressure, uint32_t raw_temperature,
                    float *pressure_pa, float *temperature_c)
{
    double pd1;
    double pd2;
    double pd3;
    double pd4;
    double out1;
    double out2;
    double t_lin;
    double press = (double)raw_pressure;

    pd1 = (double)raw_temperature - bmp_par.t1;
    pd2 = pd1 * bmp_par.t2;
    t_lin = pd2 + (pd1 * pd1) * bmp_par.t3;

    pd1 = bmp_par.p6 * t_lin;
    pd2 = bmp_par.p7 * (t_lin * t_lin);
    pd3 = bmp_par.p8 * (t_lin * t_lin * t_lin);
    out1 = bmp_par.p5 + pd1 + pd2 + pd3;

    pd1 = bmp_par.p2 * t_lin;
    pd2 = bmp_par.p3 * (t_lin * t_lin);
    pd3 = bmp_par.p4 * (t_lin * t_lin * t_lin);
    out2 = press * (bmp_par.p1 + pd1 + pd2 + pd3);

    pd1 = press * press;
    pd2 = bmp_par.p9 + bmp_par.p10 * t_lin;
    pd3 = pd1 * pd2;
    pd4 = pd3 + (press * press * press) * bmp_par.p11;

    if (temperature_c != 0)
    {
        *temperature_c = (float)t_lin;
    }
    if (pressure_pa != 0)
    {
        *pressure_pa = (float)(out1 + out2 + pd4);
    }
}

float BMP_PressureToAltitude(float pressure_pa, float reference_pa)
{
    if ((pressure_pa <= 0.0f) || (reference_pa <= 0.0f))
    {
        return 0.0f;
    }
    return 44330.0f * (1.0f - powf(pressure_pa / reference_pa, 0.19029496f));
}

uint8_t BMP_SetSeaLevelPressure(float pressure_pa)
{
    if ((pressure_pa < 30000.0f) || (pressure_pa > 120000.0f))
    {
        return 0U;
    }

    bmp_sea_level_pressure_pa = pressure_pa;
    return 1U;
}

float BMP_GetSeaLevelPressure(void)
{
    return bmp_sea_level_pressure_pa;
}

uint8_t BMP_GetChipId(void)
{
    return bmp_chip_id;
}

void BMP_GetCalibration(BMP_Calibration_t *calibration)
{
    if (calibration != 0)
    {
        *calibration = bmp_calibration;
    }
}

/* Datasheet 3.9.2: T_conv = 234 + (392 + 2020*osr_p) + (163 + 2020*osr_t) us */
float BMP_GetMeasurementTimeMs(void)
{
    return (234.0f +
            392.0f + 2020.0f * BMP_OsrFactor(bmp_config.osr_p) +
            163.0f + 2020.0f * BMP_OsrFactor(bmp_config.osr_t)) / 1000.0f;
}

float BMP_GetOdrHz(void)
{
    return 200.0f / (float)(1U << (uint8_t)bmp_config.odr);
}

BMP_Status_t BMP_ReadRegister(uint8_t reg, uint8_t *value)
{
    if (value == 0)
    {
        return BMP_ERR_ARGUMENT;
    }
    return (BMP_ReadRegisters(reg, value, 1U) != 0U) ? BMP_OK : BMP_ERR_BUS;
}

BMP_Status_t BMP_WriteRegister(uint8_t reg, uint8_t value)
{
    return (BMP_WriteRegisterRaw(reg, value) != 0U) ? BMP_OK : BMP_ERR_BUS;
}

BMP_Status_t BMP_ReadErrorReg(uint8_t *error_flags)
{
    return BMP_ReadRegister(BMP_REG_ERR, error_flags);
}

BMP_Status_t BMP_ReadStatus(uint8_t *status)
{
    return BMP_ReadRegister(BMP_REG_STATUS, status);
}

BMP_Status_t BMP_ReadEvent(uint8_t *event)
{
    return BMP_ReadRegister(BMP_REG_EVENT, event);
}

BMP_Status_t BMP_ReadSensorTime(uint32_t *sensor_time)
{
    uint8_t raw[3];

    if (sensor_time == 0)
    {
        return BMP_ERR_ARGUMENT;
    }
    if (BMP_ReadRegisters(BMP_REG_SENSORTIME, raw, 3U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    *sensor_time = BMP_U24(raw);
    return BMP_OK;
}

BMP_Status_t BMP_EnableDataReadyInt(uint8_t enable)
{
    return BMP_WriteRegister(BMP_REG_INT_CTRL,
                             (enable != 0U) ? BMP_INT_CTRL_DRDY : 0x06U);
}

BMP_Status_t BMP_ReadIntStatus(uint8_t *status)
{
    return BMP_ReadRegister(BMP_REG_INT_STATUS, status);
}

uint8_t BMP_IntPinIsHigh(void)
{
    return (uint8_t)(GPIO_ReadInputDataBit(BMP_INT_GPIO_PORT,
                                           BMP_INT_GPIO_PIN) == Bit_SET);
}

BMP_Status_t BMP_FifoEnable(uint8_t enable)
{
    if (enable != 0U)
    {
        /* data_select = filtered (IIR), no subsampling;
         * fifo_mode | press_en | temp_en, keep writing when full. */
        if ((BMP_WriteRegisterRaw(BMP_REG_FIFO_CONFIG_2, 0x08U) == 0U) ||
            (BMP_WriteRegisterRaw(BMP_REG_FIFO_CONFIG_1, 0x19U) == 0U))
        {
            return BMP_ERR_BUS;
        }
    }
    else if (BMP_WriteRegisterRaw(BMP_REG_FIFO_CONFIG_1, 0x00U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    return BMP_OK;
}

BMP_Status_t BMP_FifoFlush(void)
{
    return BMP_WriteRegister(BMP_REG_CMD, BMP_CMD_FIFO_FLUSH);
}

BMP_Status_t BMP_FifoGetLength(uint16_t *length)
{
    uint8_t raw[2];

    if (length == 0)
    {
        return BMP_ERR_ARGUMENT;
    }
    if (BMP_ReadRegisters(BMP_REG_FIFO_LENGTH, raw, 2U) == 0U)
    {
        return BMP_ERR_BUS;
    }
    *length = (uint16_t)(((uint16_t)(raw[1] & 0x01U) << 8) | raw[0]);
    return BMP_OK;
}

BMP_Status_t BMP_FifoRead(uint8_t *buffer, uint16_t length)
{
    if ((buffer == 0) || (length == 0U))
    {
        return BMP_ERR_ARGUMENT;
    }
    return (BMP_ReadRegisters(BMP_REG_FIFO_DATA, buffer, length) != 0U) ?
        BMP_OK : BMP_ERR_BUS;
}

const char *BMP_StatusString(BMP_Status_t status)
{
    switch (status)
    {
        case BMP_OK:                  return "OK";
        case BMP_ERR_BUS:             return "ERR_BUS (SPI timeout)";
        case BMP_ERR_ID:              return "ERR_ID (CHIP_ID sai)";
        case BMP_ERR_SENSOR:          return "ERR_SENSOR (ERR_REG)";
        case BMP_ERR_CALIBRATION:     return "ERR_CALIBRATION (NVM)";
        case BMP_ERR_NOT_INITIALIZED: return "ERR_NOT_INITIALIZED";
        case BMP_ERR_ARGUMENT:        return "ERR_ARGUMENT";
        case BMP_ERR_DATA:            return "ERR_DATA";
        case BMP_ERR_TIMEOUT:         return "ERR_TIMEOUT";
        case BMP_ERR_CONFIG:          return "ERR_CONFIG (OSR/ODR)";
        default:                      return "ERR_UNKNOWN";
    }
}

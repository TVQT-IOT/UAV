#include "sensor_test.h"

#include <math.h>

#include "ahrs.h"
#include "ahrs_Cfg.h"
#include "bmp.h"
#include "bmp_Cfg.h"
#include "board.h"
#include "icm.h"
#include "icm_Cfg.h"
#include "motor.h"
#include "sensor_probe.h"
#include "spi_bus.h"
#include "stm32f10x.h"
#include "uart.h"
#include "uart_Cfg.h"

/*
 * APP_MODE_SENSOR_TEST
 *
 * Khi khoi dong: chay toan bo bai test ICM-20602 (10 muc) va BMP388 (11 muc),
 * in chi tiet + PASS/FAIL ra UART. Sau do vao menu: go 1 ky tu trong Hercules
 * de stream du lieu, hieu chuan, doi dai do, ... (go 'h' de xem menu).
 */

#define ST_STREAM_NONE   0U
#define ST_STREAM_ICM    1U
#define ST_STREAM_BMP    2U
#define ST_STREAM_ATT    3U
#define ST_STREAM_ALL    4U

#define ST_BMP_POLL_MS   10U

typedef struct
{
    uint8_t passed;
    uint8_t total;
} ST_Score_t;

static ST_Score_t st_icm_score;
static ST_Score_t st_bmp_score;
static uint8_t st_icm_ready;
static uint8_t st_bmp_ready;

/* Live data used by the streaming menu. */
static ICM_Data_t st_icm;
static BMP_Data_t st_bmp;
static AHRS_t st_ahrs;
static AltEstimator_t st_alt;
static float st_ground_pressure_pa;
static float st_accel_body[3];
static float st_gyro_body[3];
static uint8_t st_icm_valid;
static uint8_t st_attitude_ready;
static uint8_t st_bmp_valid;
static uint8_t st_stream = ST_STREAM_NONE;
static uint8_t st_csv;
static uint32_t st_stream_period_ms = 100U;
static uint8_t st_range_index = 3U;

/* -------------------------------------------------------------------------- */
/* Report helpers                                                             */
/* -------------------------------------------------------------------------- */

static void ST_Begin(const char *device, uint8_t index, const char *title)
{
    UART_Printf("\r\n[%s-%02u] %s\r\n", device, (unsigned)index, title);
}

static void ST_End(ST_Score_t *score, uint8_t pass)
{
    score->total++;
    if (pass != 0U)
    {
        score->passed++;
        UART_WriteString("    => PASS\r\n");
    }
    else
    {
        UART_WriteString("    => FAIL   <<<<<<<<\r\n");
    }
    UART_Flush();
}

static void ST_Skip(ST_Score_t *score, const char *device, uint8_t index,
                    const char *title)
{
    ST_Begin(device, index, title);
    UART_WriteString("    Bo qua vi khoi tao that bai.\r\n");
    ST_End(score, 0U);
}

static float ST_Norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static const char *ST_PassText(uint8_t pass)
{
    return (pass != 0U) ? "OK" : "SAI";
}

static void ST_PrintBanner(void)
{
    RCC_ClocksTypeDef clocks;

    RCC_GetClocksFreq(&clocks);
    UART_WriteString("\r\n\r\n"
        "=====================================================\r\n"
        "  UAV SENSOR TEST - STM32F103C8T6 / ICM-20602 / BMP388\r\n"
        "=====================================================\r\n");
    UART_Printf("SYSCLK=%lu Hz  PCLK2=%lu Hz  UART1=%lu 8-N-1\r\n",
                (unsigned long)clocks.SYSCLK_Frequency,
                (unsigned long)clocks.PCLK2_Frequency,
                (unsigned long)UART_BAUD_RATE);
    UART_Printf("SPI: SLOW=%lu Hz (thanh ghi cau hinh ICM), "
                "FAST=%lu Hz (du lieu)\r\n",
                (unsigned long)SPIBus_GetSpeedHz(SPI_BUS_SPEED_SLOW),
                (unsigned long)SPIBus_GetSpeedHz(SPI_BUS_SPEED_FAST));
    UART_WriteString("Chan: SCK=PA5 MISO=PA6 MOSI=PA7 | CS_IMU=PB12 "
                     "INT_IMU=PB1 | CS_BARO=PB0 INT_BARO=PB10\r\n");
    if (clocks.SYSCLK_Frequency != 72000000UL)
    {
        UART_WriteString("CANH BAO: SYSCLK khong phai 72 MHz "
                         "(thach anh HSE 8 MHz khong chay?)\r\n");
    }
    UART_Flush();
}

/* -------------------------------------------------------------------------- */
/* ICM-20602 tests                                                            */
/* -------------------------------------------------------------------------- */

static void ST_IcmHints(uint8_t id)
{
    if (id == 0xFFU)
    {
        UART_WriteString("    Goi y: MISO luon muc 1 -> kiem tra SDO->PA6, "
                         "CS->PB12, nguon 3.3V/GND cua ICM.\r\n");
    }
    else if (id == 0x00U)
    {
        UART_WriteString("    Goi y: MISO luon muc 0 -> ICM chua co nguon "
                         "hoac SDO bi chap GND.\r\n");
    }
    else
    {
        UART_WriteString("    Goi y: ID la -> chip khac/hang nhai, hoac "
                         "nhieu SPI (day dai, thieu GND chung).\r\n");
    }
}

static uint8_t ST_IcmCollect(uint16_t samples, float accel_mean[3],
                             float gyro_mean[3], float *temp_mean,
                             uint8_t *varying)
{
    ICM_Data_t data;
    int16_t first_raw[3];
    uint16_t count;
    uint8_t axis;
    uint32_t period_us = (uint32_t)(1000000.0f / ICM_GetSampleRateHz());

    *varying = 0U;
    *temp_mean = 0.0f;
    for (axis = 0U; axis < 3U; axis++)
    {
        accel_mean[axis] = 0.0f;
        gyro_mean[axis] = 0.0f;
    }

    for (count = 0U; count < samples; count++)
    {
        Board_DelayUs(period_us);
        if (ICM_Read(&data) != ICM_OK)
        {
            return 0U;
        }
        for (axis = 0U; axis < 3U; axis++)
        {
            accel_mean[axis] += data.accel_g[axis];
            gyro_mean[axis] += data.gyro_dps[axis];
            if (count == 0U)
            {
                first_raw[axis] = data.accel_raw[axis];
            }
            else if (data.accel_raw[axis] != first_raw[axis])
            {
                *varying = 1U;
            }
        }
        *temp_mean += data.temperature_c;
    }

    for (axis = 0U; axis < 3U; axis++)
    {
        accel_mean[axis] /= (float)samples;
        gyro_mean[axis] /= (float)samples;
    }
    *temp_mean /= (float)samples;
    return 1U;
}

static void ST_IcmTestInit(void)
{
    ICM_Status_t status;
    uint8_t id = 0U;
    uint8_t index;
    uint8_t consistent = 1U;
    uint8_t pass;

    ST_Begin("ICM", 1U, "Khoi tao + doc WHO_AM_I (0x75) qua SPI");
    status = ICM_Init();
    UART_Printf("    ICM_Init() = %s\r\n", ICM_StatusString(status));
    UART_Printf("    WHO_AM_I   = 0x%02X (mong doi 0x%02X)\r\n",
                ICM_GetWhoAmI(), ICM_WHO_AM_I_VALUE);

    st_icm_ready = (uint8_t)(status == ICM_OK);
    if (st_icm_ready != 0U)
    {
        for (index = 0U; index < 5U; index++)
        {
            if ((ICM_ReadRegister(ICM_REG_WHO_AM_I, &id) != ICM_OK) ||
                (id != ICM_GetWhoAmI()))
            {
                consistent = 0U;
            }
        }
        UART_Printf("    Doc lai 5 lan: %s\r\n",
                    (consistent != 0U) ? "on dinh" : "KHONG on dinh");
        if (ICM_IsKnownId() == 0U)
        {
            UART_WriteString("    ID LA: van chay tiep cac muc sau de chan doan "
                             "(neu ICM-03/07 PASS thi chip\r\n"
                             "    tuong thich thanh ghi ICM-20602; neu FAIL "
                             "thi la chip khac/nhieu SPI).\r\n");
        }
        else if (ICM_IsExactId() == 0U)
        {
            UART_WriteString("    CANH BAO: chip tuong thich nhung khong "
                             "phai ICM-20602.\r\n");
        }
    }
    else
    {
        ST_IcmHints(ICM_GetWhoAmI());
    }

    pass = (uint8_t)((st_icm_ready != 0U) && (consistent != 0U) &&
                     (ICM_IsKnownId() != 0U));
    ST_End(&st_icm_score, pass);
}

static void ST_IcmTestRegisters(void)
{
    static const uint8_t patterns[] = {0x55U, 0xAAU, 0x0FU, 0xF0U};
    ICM_Config_t config;
    uint8_t index;
    uint8_t value = 0U;
    uint8_t pass = 1U;

    ST_Begin("ICM", 2U, "Ghi/doc lai thanh ghi (SMPLRT_DIV) - kiem tra MOSI");
    for (index = 0U; index < sizeof(patterns); index++)
    {
        if ((ICM_WriteRegister(ICM_REG_SMPLRT_DIV, patterns[index]) != ICM_OK) ||
            (ICM_ReadRegister(ICM_REG_SMPLRT_DIV, &value) != ICM_OK) ||
            (value != patterns[index]))
        {
            pass = 0U;
        }
        UART_Printf("    ghi 0x%02X -> doc 0x%02X  %s\r\n",
                    patterns[index], value,
                    ST_PassText((uint8_t)(value == patterns[index])));
    }
    ICM_GetConfig(&config);
    (void)ICM_Configure(&config);
    ST_End(&st_icm_score, pass);
}

static void ST_IcmTestData(void)
{
    float accel[3];
    float gyro[3];
    float temp;
    float norm;
    uint8_t varying;
    uint8_t pass;

    ST_Begin("ICM", 3U, "Doc accel + gyro (100 mau, de board nam yen)");
    UART_Printf("    Cau hinh: +/-%.0f g, +/-%.0f dps, %.0f Hz\r\n",
                ICM_GetAccelRangeG(), ICM_GetGyroRangeDps(),
                ICM_GetSampleRateHz());
    if (ST_IcmCollect(100U, accel, gyro, &temp, &varying) == 0U)
    {
        UART_WriteString("    Loi doc SPI.\r\n");
        ST_End(&st_icm_score, 0U);
        return;
    }
    norm = ST_Norm3(accel);
    UART_Printf("    Accel[g]  : X=%+.3f Y=%+.3f Z=%+.3f  |a|=%.3f\r\n",
                accel[0], accel[1], accel[2], norm);
    UART_Printf("    Gyro[dps] : X=%+.2f Y=%+.2f Z=%+.2f (chua tru bias)\r\n",
                gyro[0], gyro[1], gyro[2]);
    UART_Printf("    Du lieu thay doi theo nhieu: %s ; |a| ~ 1 g: %s\r\n",
                (varying != 0U) ? "co" : "KHONG (bi treo?)",
                ST_PassText((uint8_t)((norm > 0.9f) && (norm < 1.1f))));
    pass = (uint8_t)((varying != 0U) && (norm > 0.9f) && (norm < 1.1f) &&
                     (fabsf(gyro[0]) < 20.0f) && (fabsf(gyro[1]) < 20.0f) &&
                     (fabsf(gyro[2]) < 20.0f));
    ST_End(&st_icm_score, pass);
}

static void ST_IcmTestTemperature(void)
{
    ICM_Data_t data = {0};
    uint8_t pass;

    ST_Begin("ICM", 4U, "Cam bien nhiet do trong chip");
    pass = (uint8_t)(ICM_Read(&data) == ICM_OK);
    UART_Printf("    Temp = %.2f C (raw %d)\r\n",
                data.temperature_c, (int)data.temperature_raw);
    pass = (uint8_t)(pass && (data.temperature_c > -20.0f) &&
                     (data.temperature_c < 70.0f));
    ST_End(&st_icm_score, pass);
}

static void ST_IcmTestDataReady(void)
{
    uint32_t start;
    uint32_t count = 0U;
    uint8_t status;
    float rate;
    float expected = ICM_GetSampleRateHz();
    uint8_t pass;

    ST_Begin("ICM", 5U, "Co DATA_RDY (INT_STATUS) - do toc do lay mau");
    (void)ICM_EnableDataReadyInt(1U);
    (void)ICM_ReadIntStatus(&status);
    start = Board_GetTick();
    while ((uint32_t)(Board_GetTick() - start) < 500U)
    {
        if ((ICM_ReadIntStatus(&status) == ICM_OK) && ((status & 0x01U) != 0U))
        {
            count++;
        }
    }
    rate = (float)count * 2.0f;
    UART_Printf("    Do duoc %.0f Hz (mong doi %.0f Hz)\r\n", rate, expected);
    pass = (uint8_t)((rate > expected * 0.85f) && (rate < expected * 1.15f));
    ST_End(&st_icm_score, pass);
}

static void ST_IcmTestIntPin(void)
{
    uint32_t start;
    uint32_t count = 0U;
    uint8_t status;
    float rate;
    float expected = ICM_GetSampleRateHz();
    uint8_t pass;

    ST_Begin("ICM", 6U, "Chan ngat INT -> PB1 (latched, xoa khi doc)");
    (void)ICM_ReadIntStatus(&status);
    start = Board_GetTick();
    while ((uint32_t)(Board_GetTick() - start) < 500U)
    {
        if (ICM_IntPinIsHigh() != 0U)
        {
            count++;
            (void)ICM_ReadIntStatus(&status);     /* clears INT */
        }
    }
    rate = (float)count * 2.0f;
    UART_Printf("    So xung tren PB1: %.0f Hz (mong doi %.0f Hz)\r\n",
                rate, expected);
    pass = (uint8_t)((rate > expected * 0.85f) && (rate < expected * 1.15f));
    if (count == 0U)
    {
        UART_WriteString("    Goi y: PB1 khong len muc 1 -> kiem tra day "
                         "INT cua ICM toi PB1.\r\n");
    }
    ST_End(&st_icm_score, pass);
}

static void ST_IcmTestSelfTest(void)
{
    ICM_SelfTestResult_t result;
    ICM_Status_t status;
    uint8_t axis;
    static const char axis_name[3] = {'X', 'Y', 'Z'};

    ST_Begin("ICM", 7U, "Self-test nha san xuat (gyro + accel, ~1 s)");
    status = ICM_SelfTest(&result);
    if ((status != ICM_OK) && (status != ICM_ERR_SELFTEST))
    {
        UART_Printf("    Loi: %s\r\n", ICM_StatusString(status));
        ST_End(&st_icm_score, 0U);
        return;
    }
    UART_WriteString("    Truc | Gyro STR[dps] ti_le OTP offset[dps] |"
                     " Accel STR[g] ti_le OTP\r\n");
    for (axis = 0U; axis < 3U; axis++)
    {
        UART_Printf("     %c   |   %7.1f  %5.2f %3u  %+6.2f     |"
                    "  %6.3f  %5.2f %3u\r\n",
                    axis_name[axis],
                    result.gyro_response_dps[axis], result.gyro_ratio[axis],
                    (unsigned)result.gyro_otp[axis],
                    result.gyro_offset_dps[axis],
                    result.accel_response_g[axis], result.accel_ratio[axis],
                    (unsigned)result.accel_otp[axis]);
    }
    UART_Printf("    Gyro: %s (ti le > 0.5)  Accel: %s (0.5 < ti le < 1.5)\r\n",
                (result.gyro_pass != 0U) ? "PASS" : "FAIL",
                (result.accel_pass != 0U) ? "PASS" : "FAIL");
    ST_End(&st_icm_score, (uint8_t)(status == ICM_OK));
}

static void ST_IcmTestGyroCal(void)
{
    ICM_CalResult_t result;
    ICM_Status_t status;

    ST_Begin("ICM", 8U, "Hieu chuan bias gyro (1000 mau, GIU YEN board)");
    status = ICM_CalibrateGyro(1000U, &result);
    if ((status == ICM_OK) || (status == ICM_ERR_MOTION))
    {
        UART_Printf("    Trung binh[dps]: X=%+.3f Y=%+.3f Z=%+.3f\r\n",
                    result.mean[0], result.mean[1], result.mean[2]);
        UART_Printf("    Nhieu[dps]: X=%.3f Y=%.3f Z=%.3f (RMS)\r\n",
                    result.std_dev[0], result.std_dev[1], result.std_dev[2]);
    }
    UART_Printf("    Ket qua: %s\r\n", ICM_StatusString(status));
    ST_End(&st_icm_score, (uint8_t)(status == ICM_OK));
}

static void ST_IcmTestFifo(void)
{
    ICM_Data_t packet;
    uint16_t count = 0U;
    uint8_t pass;
    float norm = 0.0f;

    ST_Begin("ICM", 9U, "FIFO (accel+temp+gyro, goi 14 byte)");
    pass = (uint8_t)(ICM_FifoEnable(1U) == ICM_OK);
    Board_DelayMs(20U);
    pass = (uint8_t)(pass && (ICM_FifoGetCount(&count) == ICM_OK));
    UART_Printf("    Sau 20 ms: FIFO_COUNT = %u byte (~%u goi, mong doi ~%u)\r\n",
                (unsigned)count, (unsigned)(count / ICM_FIFO_PACKET_BYTES),
                (unsigned)(ICM_GetSampleRateHz() * 0.02f));
    if (pass && (count >= ICM_FIFO_PACKET_BYTES))
    {
        pass = (uint8_t)(ICM_FifoReadPacket(&packet) == ICM_OK);
        norm = ST_Norm3(packet.accel_g);
        UART_Printf("    Goi dau: A=(%+.3f %+.3f %+.3f) g |a|=%.3f "
                    "G=(%+.1f %+.1f %+.1f) dps\r\n",
                    packet.accel_g[0], packet.accel_g[1], packet.accel_g[2],
                    norm, packet.gyro_dps[0], packet.gyro_dps[1],
                    packet.gyro_dps[2]);
    }
    (void)ICM_FifoEnable(0U);
    pass = (uint8_t)(pass && (count >= ICM_FIFO_PACKET_BYTES) &&
                     ((count % ICM_FIFO_PACKET_BYTES) == 0U) &&
                     (count <= ICM_FIFO_SIZE_BYTES) &&
                     (norm > 0.85f) && (norm < 1.15f));
    ST_End(&st_icm_score, pass);
}

static void ST_IcmTestRanges(void)
{
    ICM_Config_t saved;
    ICM_Config_t config;
    float accel[3];
    float gyro[3];
    float temp;
    float norm;
    float gyro_max;
    uint8_t varying;
    uint8_t fs;
    uint8_t ok;
    uint8_t pass = 1U;

    ST_Begin("ICM", 10U, "Doi 4 dai do accel/gyro (2..16 g, 250..2000 dps)");
    ICM_GetConfig(&saved);
    config = saved;
    for (fs = 0U; fs < 4U; fs++)
    {
        config.accel_fs = (ICM_AccelFs_t)fs;
        config.gyro_fs = (ICM_GyroFs_t)fs;
        ok = (uint8_t)(ICM_Configure(&config) == ICM_OK);
        Board_DelayMs(30U);
        ok = (uint8_t)(ok && ST_IcmCollect(30U, accel, gyro, &temp, &varying));
        norm = ST_Norm3(accel);
        gyro_max = fabsf(gyro[0]);
        if (fabsf(gyro[1]) > gyro_max)
        {
            gyro_max = fabsf(gyro[1]);
        }
        if (fabsf(gyro[2]) > gyro_max)
        {
            gyro_max = fabsf(gyro[2]);
        }
        ok = (uint8_t)(ok && (norm > 0.9f) && (norm < 1.1f) &&
                       (gyro_max < 3.0f));
        UART_Printf("    +/-%2.0f g  : |a|=%.3f g | +/-%4.0f dps: max|w|=%.2f dps"
                    "  %s\r\n",
                    ICM_GetAccelRangeG(), norm, ICM_GetGyroRangeDps(),
                    gyro_max, ST_PassText(ok));
        if (ok == 0U)
        {
            pass = 0U;
        }
    }
    (void)ICM_Configure(&saved);
    st_range_index = (uint8_t)saved.accel_fs;
    ST_End(&st_icm_score, pass);
}

static void ST_RunIcmTests(void)
{
    st_icm_score.passed = 0U;
    st_icm_score.total = 0U;
    UART_WriteString("\r\n############ ICM-20602 (IMU 6 truc) ############\r\n");

    ST_IcmTestInit();
    if (st_icm_ready == 0U)
    {
        ST_Skip(&st_icm_score, "ICM", 2U, "Ghi/doc lai thanh ghi");
        ST_Skip(&st_icm_score, "ICM", 3U, "Doc accel + gyro");
        ST_Skip(&st_icm_score, "ICM", 4U, "Nhiet do");
        ST_Skip(&st_icm_score, "ICM", 5U, "DATA_RDY");
        ST_Skip(&st_icm_score, "ICM", 6U, "Chan INT PB1");
        ST_Skip(&st_icm_score, "ICM", 7U, "Self-test");
        ST_Skip(&st_icm_score, "ICM", 8U, "Hieu chuan gyro");
        ST_Skip(&st_icm_score, "ICM", 9U, "FIFO");
        ST_Skip(&st_icm_score, "ICM", 10U, "Dai do");
        return;
    }
    ST_IcmTestRegisters();
    ST_IcmTestData();
    ST_IcmTestTemperature();
    ST_IcmTestDataReady();
    ST_IcmTestIntPin();
    ST_IcmTestSelfTest();
    ST_IcmTestGyroCal();
    ST_IcmTestFifo();
    ST_IcmTestRanges();
}

/* -------------------------------------------------------------------------- */
/* BMP388 tests                                                               */
/* -------------------------------------------------------------------------- */

static void ST_BmpDefaultConfig(void)
{
    BMP_Config_t config;

    config.osr_p = BMP_DEFAULT_OSR_P;
    config.osr_t = BMP_DEFAULT_OSR_T;
    config.odr = BMP_DEFAULT_ODR;
    config.iir = BMP_DEFAULT_IIR;
    (void)BMP_Configure(&config, BMP_MODE_NORMAL);
}

static void ST_BmpTestInit(void)
{
    BMP_Status_t status;
    uint8_t id = BMP_GetChipId();

    ST_Begin("BMP", 1U, "Khoi tao + doc CHIP_ID (0x00) qua SPI");
    status = BMP_Init();
    id = BMP_GetChipId();
    UART_Printf("    BMP_Init() = %s\r\n", BMP_StatusString(status));
    UART_Printf("    CHIP_ID    = 0x%02X (0x50 = BMP388, 0x60 = BMP390)\r\n", id);
    st_bmp_ready = (uint8_t)(status == BMP_OK);
    if (status == BMP_ERR_ID)
    {
        if (id == 0xFFU)
        {
            UART_WriteString("    Goi y: MISO muc 1 -> kiem tra SDO->PA6, "
                             "CS->PB0, nguon VIN/GND cua BMP.\r\n");
        }
        else if (id == 0x00U)
        {
            UART_WriteString("    Goi y: MISO muc 0 -> BMP chua co nguon.\r\n");
        }
        else
        {
            UART_WriteString("    Goi y: ID la -> module khong phai BMP388/390 "
                             "(vd BMP280/BME280) hoac nhieu SPI.\r\n");
        }
    }
    ST_End(&st_bmp_score, st_bmp_ready);
}

static void ST_BmpTestReset(void)
{
    BMP_Status_t status;
    uint8_t event = 0U;
    uint8_t error_flags = 0xFFU;
    uint8_t pass;

    ST_Begin("BMP", 2U, "Soft reset (CMD 0xB6) + thanh ghi ERR / EVENT");
    status = BMP_SoftReset();
    (void)BMP_ReadEvent(&event);
    (void)BMP_ReadErrorReg(&error_flags);
    UART_Printf("    Soft reset: %s | EVENT.por_detected=%u | ERR=0x%02X\r\n",
                BMP_StatusString(status), (unsigned)(event & 0x01U),
                error_flags);
    pass = (uint8_t)((status == BMP_OK) && ((error_flags & 0x07U) == 0U));

    status = BMP_Init();          /* restore configuration after reset */
    UART_Printf("    Khoi tao lai: %s\r\n", BMP_StatusString(status));
    pass = (uint8_t)(pass && (status == BMP_OK));
    ST_End(&st_bmp_score, pass);
}

static void ST_BmpTestCalibration(void)
{
    BMP_Calibration_t c;

    ST_Begin("BMP", 3U, "Doc he so hieu chuan NVM (0x31..0x45)");
    BMP_GetCalibration(&c);
    UART_Printf("    T1=%u T2=%u T3=%d\r\n",
                (unsigned)c.t1, (unsigned)c.t2, (int)c.t3);
    UART_Printf("    P1=%d P2=%d P3=%d P4=%d P5=%u P6=%u\r\n",
                (int)c.p1, (int)c.p2, (int)c.p3, (int)c.p4,
                (unsigned)c.p5, (unsigned)c.p6);
    UART_Printf("    P7=%d P8=%d P9=%d P10=%d P11=%d\r\n",
                (int)c.p7, (int)c.p8, (int)c.p9, (int)c.p10, (int)c.p11);
    ST_End(&st_bmp_score, (uint8_t)((c.t1 != 0U) && (c.t2 != 0U) &&
                                    (c.p5 != 0U)));
}

static void ST_BmpTestRegisters(void)
{
    static const uint8_t patterns[] = {0x15U, 0x2AU};
    uint8_t index;
    uint8_t value = 0U;
    uint8_t pass = 1U;

    ST_Begin("BMP", 4U, "Ghi/doc lai thanh ghi (OSR) - kiem tra MOSI");
    (void)BMP_WriteRegister(BMP_REG_PWR_CTRL, 0x03U);    /* sleep */
    for (index = 0U; index < sizeof(patterns); index++)
    {
        if ((BMP_WriteRegister(BMP_REG_OSR, patterns[index]) != BMP_OK) ||
            (BMP_ReadRegister(BMP_REG_OSR, &value) != BMP_OK) ||
            (value != patterns[index]))
        {
            pass = 0U;
        }
        UART_Printf("    ghi 0x%02X -> doc 0x%02X  %s\r\n",
                    patterns[index], value,
                    ST_PassText((uint8_t)(value == patterns[index])));
    }
    ST_BmpDefaultConfig();
    ST_End(&st_bmp_score, pass);
}

static void ST_BmpTestForced(void)
{
    BMP_Data_t data;
    BMP_Status_t status;
    uint8_t pass;

    ST_Begin("BMP", 5U, "Do 1 lan o che do FORCED");
    status = BMP_ReadForced(&data);
    UART_Printf("    Ket qua: %s | thoi gian do %.1f ms\r\n",
                BMP_StatusString(status), BMP_GetMeasurementTimeMs());
    if (status == BMP_OK)
    {
        UART_Printf("    P = %.2f Pa (%.2f hPa) | T = %.2f C | "
                    "Alt(1013.25 hPa) = %.1f m\r\n",
                    data.pressure_pa, data.pressure_pa / 100.0f,
                    data.temperature_c, data.altitude_m);
        UART_Printf("    raw P = %lu, raw T = %lu\r\n",
                    (unsigned long)data.pressure_raw,
                    (unsigned long)data.temperature_raw);
    }
    pass = (uint8_t)((status == BMP_OK) &&
                     (data.pressure_pa > 80000.0f) &&
                     (data.pressure_pa < 110000.0f) &&
                     (data.temperature_c > -20.0f) &&
                     (data.temperature_c < 60.0f));
    ST_BmpDefaultConfig();
    ST_End(&st_bmp_score, pass);
}

static void ST_BmpTestNormalOdr(void)
{
    BMP_Data_t data;
    uint32_t start;
    uint32_t count = 0U;
    float expected;
    uint8_t pass;

    ST_Begin("BMP", 6U, "Che do NORMAL - do toc do ODR (co drdy trong STATUS)");
    ST_BmpDefaultConfig();
    expected = BMP_GetOdrHz();
    Board_DelayMs(100U);
    (void)BMP_Read(&data);
    start = Board_GetTick();
    while ((uint32_t)(Board_GetTick() - start) < 1000U)
    {
        if (BMP_Read(&data) == BMP_OK)
        {
            count++;
        }
        Board_DelayMs(2U);
    }
    UART_Printf("    Do duoc %lu mau/s (ODR cau hinh %.1f Hz)\r\n",
                (unsigned long)count, expected);
    pass = (uint8_t)(((float)count > expected * 0.8f) &&
                     ((float)count < expected * 1.2f));
    ST_End(&st_bmp_score, pass);
}

static void ST_BmpTestIntPin(void)
{
    uint32_t start;
    uint32_t count = 0U;
    uint32_t reg_count = 0U;
    uint8_t status;
    float expected = BMP_GetOdrHz();
    uint8_t pass;

    ST_Begin("BMP", 7U, "Ngat data-ready -> chan INT PB10 + INT_STATUS");
    (void)BMP_EnableDataReadyInt(1U);
    (void)BMP_ReadIntStatus(&status);
    start = Board_GetTick();
    while ((uint32_t)(Board_GetTick() - start) < 1000U)
    {
        if (BMP_IntPinIsHigh() != 0U)
        {
            count++;
            (void)BMP_ReadIntStatus(&status);      /* clears latch */
            if ((status & BMP_INT_STATUS_DRDY) != 0U)
            {
                reg_count++;
            }
        }
    }
    UART_Printf("    Xung PB10: %lu/s | INT_STATUS.drdy: %lu/s "
                "(mong doi %.0f)\r\n",
                (unsigned long)count, (unsigned long)reg_count, expected);
    if (count == 0U)
    {
        UART_WriteString("    Goi y: PB10 khong len muc 1 -> kiem tra day "
                         "INT cua BMP toi PB10.\r\n");
    }
    pass = (uint8_t)(((float)count > expected * 0.8f) &&
                     ((float)count < expected * 1.2f));
    ST_End(&st_bmp_score, pass);
}

static void ST_BmpTestSensorTime(void)
{
    uint32_t t1 = 0U;
    uint32_t t2 = 0U;
    uint32_t delta;
    uint8_t pass;

    ST_Begin("BMP", 8U, "Bo dem SENSORTIME (24 bit)");
    pass = (uint8_t)(BMP_ReadSensorTime(&t1) == BMP_OK);
    Board_DelayMs(200U);
    pass = (uint8_t)(pass && (BMP_ReadSensorTime(&t2) == BMP_OK));
    delta = (t2 - t1) & 0x00FFFFFFUL;
    UART_Printf("    t1=%lu t2=%lu -> tang %lu sau 200 ms\r\n",
                (unsigned long)t1, (unsigned long)t2, (unsigned long)delta);
    ST_End(&st_bmp_score, (uint8_t)(pass && (delta > 0U)));
}

static uint8_t ST_BmpNoise(BMP_Iir_t iir, float *mean_pa, float *std_pa)
{
    BMP_Config_t config;
    BMP_Data_t data;
    double sum = 0.0;
    double sum_sq = 0.0;
    uint16_t count = 0U;
    uint32_t start;

    config.osr_p = BMP_DEFAULT_OSR_P;
    config.osr_t = BMP_DEFAULT_OSR_T;
    config.odr = BMP_ODR_50HZ;
    config.iir = iir;
    if (BMP_Configure(&config, BMP_MODE_NORMAL) != BMP_OK)
    {
        return 0U;
    }

    start = Board_GetTick();          /* let the IIR settle */
    while ((uint32_t)(Board_GetTick() - start) < 1500U)
    {
        (void)BMP_Read(&data);
        Board_DelayMs(5U);
    }

    start = Board_GetTick();
    while ((count < 50U) && ((uint32_t)(Board_GetTick() - start) < 3000U))
    {
        if (BMP_Read(&data) == BMP_OK)
        {
            sum += data.pressure_pa;
            sum_sq += (double)data.pressure_pa * (double)data.pressure_pa;
            count++;
        }
        Board_DelayMs(2U);
    }
    if (count < 20U)
    {
        return 0U;
    }
    *mean_pa = (float)(sum / count);
    *std_pa = (float)sqrt(fabs((sum_sq / count) -
                               (sum / count) * (sum / count)));
    return 1U;
}

static void ST_BmpTestNoise(void)
{
    float mean_off = 0.0f;
    float std_off = 0.0f;
    float mean_iir = 0.0f;
    float std_iir = 0.0f;
    uint8_t pass;

    ST_Begin("BMP", 9U, "Do nhieu ap suat: IIR tat vs IIR=15 (50 mau, ~5 s)");
    pass = ST_BmpNoise(BMP_IIR_OFF, &mean_off, &std_off);
    pass = (uint8_t)(pass && ST_BmpNoise(BMP_IIR_COEF_15, &mean_iir, &std_iir));
    UART_Printf("    IIR tat : P=%.2f Pa  nhieu=%.2f Pa (~%.1f cm)\r\n",
                mean_off, std_off, std_off * 8.4f);
    UART_Printf("    IIR 15  : P=%.2f Pa  nhieu=%.2f Pa (~%.1f cm)\r\n",
                mean_iir, std_iir, std_iir * 8.4f);
    pass = (uint8_t)(pass && (std_off < 10.0f) &&
                     (std_iir <= (std_off * 1.2f) + 0.1f));
    ST_BmpDefaultConfig();
    ST_End(&st_bmp_score, pass);
}

static void ST_BmpTestFifo(void)
{
    uint8_t buffer[140];
    uint16_t length = 0U;
    uint16_t index = 0U;
    uint16_t frames = 0U;
    float p_first = 0.0f;
    float t_first = 0.0f;
    float p_last = 0.0f;
    float t_last = 0.0f;
    uint8_t pass;

    ST_Begin("BMP", 10U, "FIFO (khung P+T 0x94, 7 byte)");
    ST_BmpDefaultConfig();
    pass = (uint8_t)((BMP_FifoEnable(1U) == BMP_OK) &&
                     (BMP_FifoFlush() == BMP_OK));
    Board_DelayMs(200U);
    pass = (uint8_t)(pass && (BMP_FifoGetLength(&length) == BMP_OK));
    UART_Printf("    Sau 200 ms: FIFO_LENGTH = %u byte\r\n", (unsigned)length);

    if (pass && (length > 0U))
    {
        if (length > sizeof(buffer))
        {
            length = sizeof(buffer);
        }
        pass = (uint8_t)(BMP_FifoRead(buffer, length) == BMP_OK);
        while (pass && (index < length))
        {
            uint8_t header = buffer[index];

            if ((header == BMP_FIFO_FRAME_PRESS_TEMP) && ((index + 7U) <= length))
            {
                uint32_t raw_t = (uint32_t)buffer[index + 1U] |
                                 ((uint32_t)buffer[index + 2U] << 8) |
                                 ((uint32_t)buffer[index + 3U] << 16);
                uint32_t raw_p = (uint32_t)buffer[index + 4U] |
                                 ((uint32_t)buffer[index + 5U] << 8) |
                                 ((uint32_t)buffer[index + 6U] << 16);

                BMP_Compensate(raw_p, raw_t, &p_last, &t_last);
                if (frames == 0U)
                {
                    p_first = p_last;
                    t_first = t_last;
                }
                frames++;
                index = (uint16_t)(index + 7U);
            }
            else if (header == BMP_FIFO_FRAME_TIME)
            {
                index = (uint16_t)(index + 4U);
            }
            else if ((header == BMP_FIFO_FRAME_EMPTY) ||
                     (header == BMP_FIFO_FRAME_CFG_ERR) ||
                     (header == BMP_FIFO_FRAME_CFG_CHG))
            {
                index = (uint16_t)(index + 2U);
            }
            else
            {
                break;
            }
        }
        UART_Printf("    %u khung P+T | dau: P=%.2f Pa T=%.2f C | "
                    "cuoi: P=%.2f Pa T=%.2f C\r\n",
                    (unsigned)frames, p_first, t_first, p_last, t_last);
    }
    (void)BMP_FifoEnable(0U);
    (void)BMP_FifoFlush();
    pass = (uint8_t)(pass && (frames >= 5U) &&
                     (p_first > 80000.0f) && (p_first < 110000.0f) &&
                     (t_first > -20.0f) && (t_first < 60.0f));
    ST_End(&st_bmp_score, pass);
}

static void ST_BmpTestConfigError(void)
{
    uint8_t error_flags = 0U;
    BMP_Status_t status;
    uint8_t pass;

    ST_Begin("BMP", 11U, "Phat hien cau hinh sai (OSR x32 + ODR 200 Hz)");
    (void)BMP_WriteRegister(BMP_REG_PWR_CTRL, 0x03U);
    (void)BMP_ReadErrorReg(&error_flags);                  /* clear */
    (void)BMP_WriteRegister(BMP_REG_OSR, 0x2DU);           /* x32 / x32 */
    (void)BMP_WriteRegister(BMP_REG_ODR, 0x00U);           /* 200 Hz    */
    (void)BMP_WriteRegister(BMP_REG_PWR_CTRL, 0x33U);      /* normal    */
    Board_DelayMs(20U);
    pass = (uint8_t)(BMP_ReadErrorReg(&error_flags) == BMP_OK);
    UART_Printf("    ERR = 0x%02X -> conf_err = %u (mong doi 1)\r\n",
                error_flags, (unsigned)((error_flags >> 2) & 0x01U));
    pass = (uint8_t)(pass && ((error_flags & BMP_ERR_CONF) != 0U));

    status = BMP_Init();
    UART_Printf("    Khoi tao lai: %s\r\n", BMP_StatusString(status));
    ST_End(&st_bmp_score, (uint8_t)(pass && (status == BMP_OK)));
}

static void ST_RunBmpTests(void)
{
    st_bmp_score.passed = 0U;
    st_bmp_score.total = 0U;
    UART_WriteString("\r\n############ BMP388 (ap suat / do cao) ############\r\n");

    ST_BmpTestInit();
    if (st_bmp_ready == 0U)
    {
        ST_Skip(&st_bmp_score, "BMP", 2U, "Soft reset");
        ST_Skip(&st_bmp_score, "BMP", 3U, "He so hieu chuan");
        ST_Skip(&st_bmp_score, "BMP", 4U, "Ghi/doc thanh ghi");
        ST_Skip(&st_bmp_score, "BMP", 5U, "Che do FORCED");
        ST_Skip(&st_bmp_score, "BMP", 6U, "Che do NORMAL/ODR");
        ST_Skip(&st_bmp_score, "BMP", 7U, "Chan INT PB10");
        ST_Skip(&st_bmp_score, "BMP", 8U, "SENSORTIME");
        ST_Skip(&st_bmp_score, "BMP", 9U, "Nhieu / IIR");
        ST_Skip(&st_bmp_score, "BMP", 10U, "FIFO");
        ST_Skip(&st_bmp_score, "BMP", 11U, "Cau hinh sai");
        return;
    }
    ST_BmpTestReset();
    ST_BmpTestCalibration();
    ST_BmpTestRegisters();
    ST_BmpTestForced();
    ST_BmpTestNormalOdr();
    ST_BmpTestIntPin();
    ST_BmpTestSensorTime();
    ST_BmpTestNoise();
    ST_BmpTestFifo();
    ST_BmpTestConfigError();
}

/* -------------------------------------------------------------------------- */
/* Live data / streaming                                                      */
/* -------------------------------------------------------------------------- */

static void ST_SetGroundReference(void)
{
    BMP_Data_t data;
    float sum = 0.0f;
    uint8_t count = 0U;
    uint32_t start = Board_GetTick();

    if (st_bmp_ready == 0U)
    {
        return;
    }
    while ((count < 20U) && ((uint32_t)(Board_GetTick() - start) < 1500U))
    {
        if (BMP_Read(&data) == BMP_OK)
        {
            sum += data.pressure_pa;
            count++;
        }
        Board_DelayMs(5U);
    }
    if (count > 0U)
    {
        st_ground_pressure_pa = sum / (float)count;
        Alt_Init(&st_alt);
        UART_Printf("Moc do cao 0 m: P0 = %.2f Pa\r\n", st_ground_pressure_pa);
    }
}

static void ST_ResetAttitude(void)
{
    /* The live loop will seed the quaternion from the next valid sample. */
    st_attitude_ready = 0U;
    st_icm_valid = 0U;
}

static void ST_PrintMenu(void)
{
    UART_WriteString("\r\n------------- MENU (go 1 ky tu roi Send) -------------\r\n"
        " h : menu nay            t : chay lai TOAN BO test\r\n"
        " 1 : chi test ICM-20602  2 : chi test BMP388\r\n"
        " i : stream ICM (accel/gyro/nhiet do, truc CHIP)\r\n"
        " b : stream BMP (ap suat/nhiet do/do cao)\r\n"
        " f : stream goc Roll/Pitch/Yaw (loc Mahony) + do cao loc\r\n"
        " a : stream tat ca       x : dung stream\r\n"
        " g : hieu chuan gyro (giu yen)\r\n"
        " l : hieu chuan accel (dat PHANG, mat chip len/xuong)\r\n"
        " r : doi dai do ICM (2g/250 -> 4g/500 -> 8g/1000 -> 16g/2000)\r\n"
        " z : dat do cao hien tai = 0 m\r\n"
        " c : bat/tat CSV (dung de ve do thi)\r\n"
        " + / - : tang/giam toc do stream (5..50 Hz)\r\n"
        "------------------------------------------------------\r\n");
    UART_Flush();
}

static void ST_PrintSummary(void)
{
    UART_WriteString("\r\n================== TONG KET ==================\r\n");
    UART_Printf(" ICM-20602 : %u/%u muc PASS %s\r\n",
                (unsigned)st_icm_score.passed, (unsigned)st_icm_score.total,
                (st_icm_score.passed == st_icm_score.total) ? "" : "<<< CO LOI");
    UART_Printf(" BMP388    : %u/%u muc PASS %s\r\n",
                (unsigned)st_bmp_score.passed, (unsigned)st_bmp_score.total,
                (st_bmp_score.passed == st_bmp_score.total) ? "" : "<<< CO LOI");
    UART_WriteString("==============================================\r\n");
    UART_Flush();
}

static void ST_PrintCsvHeader(void)
{
    UART_WriteString("t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_imu_c,"
                     "p_pa,temp_baro_c,alt_rel_m,roll_deg,pitch_deg,yaw_deg,"
                     "alt_est_m,vz_mps\r\n");
}

static void ST_StreamLine(void)
{
    uint32_t now = Board_GetTick();
    float alt_rel = 0.0f;
    float acc_roll;
    float acc_pitch;

    if (st_bmp_valid != 0U)
    {
        alt_rel = BMP_PressureToAltitude(st_bmp.pressure_pa,
                                         st_ground_pressure_pa);
    }

    if (st_csv != 0U)
    {
        UART_Printf("%lu,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,",
                    (unsigned long)now,
                    st_icm.accel_g[0], st_icm.accel_g[1], st_icm.accel_g[2],
                    st_icm.gyro_dps[0], st_icm.gyro_dps[1], st_icm.gyro_dps[2],
                    st_icm.temperature_c);
        UART_Printf("%.2f,%.2f,%.3f,", st_bmp.pressure_pa, st_bmp.temperature_c, alt_rel);
        if ((st_attitude_ready != 0U) && (st_icm_valid != 0U))
        {
            UART_Printf("%.2f,%.2f,%.2f,", st_ahrs.roll_deg, st_ahrs.pitch_deg,
                        st_ahrs.yaw_deg);
        }
        else
        {
            UART_WriteString("nan,nan,nan,");
        }
        UART_Printf("%.3f,%.3f\r\n", st_alt.altitude_m, st_alt.velocity_mps);
        return;
    }

    if (((st_stream == ST_STREAM_ICM) || (st_stream == ST_STREAM_ALL)) &&
        (st_icm_valid != 0U))
    {
        UART_Printf("ICM %7lu | A[g] %+.3f %+.3f %+.3f |a|=%.3f | "
                    "G[dps] %+7.2f %+7.2f %+7.2f | T=%.2fC\r\n",
                    (unsigned long)now,
                    st_icm.accel_g[0], st_icm.accel_g[1], st_icm.accel_g[2],
                    ST_Norm3(st_icm.accel_g),
                    st_icm.gyro_dps[0], st_icm.gyro_dps[1], st_icm.gyro_dps[2],
                    st_icm.temperature_c);
    }
    if (((st_stream == ST_STREAM_BMP) || (st_stream == ST_STREAM_ALL)) &&
        (st_bmp_valid != 0U))
    {
        UART_Printf("BMP %7lu | P=%.2f Pa | T=%.2fC | Alt(QNH)=%.2f m | "
                    "Alt rel=%+.2f m | loc=%+.2f m\r\n",
                    (unsigned long)now, st_bmp.pressure_pa,
                    st_bmp.temperature_c, st_bmp.altitude_m, alt_rel,
                    st_alt.baro_altitude_m);
    }
    if ((st_stream == ST_STREAM_ATT) || (st_stream == ST_STREAM_ALL))
    {
        if ((st_attitude_ready == 0U) || (st_icm_valid == 0U))
        {
            UART_WriteString("ATT: cho mau IMU hop le\r\n");
            return;
        }
        AHRS_AccelAngles(st_accel_body, &acc_roll, &acc_pitch);
        UART_Printf("ATT %7lu | Roll=%+7.2f Pitch=%+7.2f Yaw=%+7.2f | "
                    "accRoll=%+7.2f accPitch=%+7.2f | h=%+.2f m vz=%+.2f m/s\r\n",
                    (unsigned long)now, st_ahrs.roll_deg, st_ahrs.pitch_deg,
                    st_ahrs.yaw_deg, acc_roll, acc_pitch,
                    st_alt.altitude_m, st_alt.velocity_mps);
    }
}

static void ST_CycleRange(void)
{
    ICM_Config_t config;

    if (st_icm_ready == 0U)
    {
        return;
    }
    st_range_index = (uint8_t)((st_range_index + 1U) & 0x03U);
    ICM_GetConfig(&config);
    config.accel_fs = (ICM_AccelFs_t)st_range_index;
    config.gyro_fs = (ICM_GyroFs_t)st_range_index;
    UART_Printf("Dai do ICM: +/-%u g, +/-%u dps -> %s\r\n",
                (unsigned)(2U << st_range_index),
                (unsigned)(250U << st_range_index),
                ICM_StatusString(ICM_Configure(&config)));
}

static void ST_CalibrateGyroCommand(void)
{
    ICM_CalResult_t result;
    ICM_Status_t status;

    if (st_icm_ready == 0U)
    {
        return;
    }
    UART_WriteString("Hieu chuan gyro... giu yen 2 s\r\n");
    UART_Flush();
    status = ICM_CalibrateGyro(1000U, &result);
    if (status == ICM_OK)
    {
        UART_Printf("Gyro bias[dps] X=%+.3f Y=%+.3f Z=%+.3f nhieu=%.3f/%.3f/%.3f\r\n",
                    result.bias[0], result.bias[1], result.bias[2],
                    result.std_dev[0], result.std_dev[1], result.std_dev[2]);
        ST_ResetAttitude();
    }
    else
    {
        UART_Printf("Gyro: %s; khong doi bias.\r\n", ICM_StatusString(status));
    }
}

static void ST_CalibrateAccelCommand(void)
{
    ICM_CalResult_t result;
    ICM_Status_t status;

    if (st_icm_ready == 0U)
    {
        return;
    }
    UART_WriteString("Hieu chuan accel... dat board PHANG va giu yen\r\n");
    UART_Flush();
    status = ICM_CalibrateAccelLevel(500U, &result);
    if (status == ICM_OK)
    {
        UART_Printf("Accel trung binh[g] X=%+.4f Y=%+.4f Z=%+.4f -> OK\r\n",
                    result.mean[0], result.mean[1], result.mean[2]);
        UART_WriteString("De luu vinh vien, sua trong icm_Cfg.h:\r\n");
        UART_Printf("  #define ICM_ACCEL_BIAS_X_G  (%.4ff)\r\n", result.bias[0]);
        UART_Printf("  #define ICM_ACCEL_BIAS_Y_G  (%.4ff)\r\n", result.bias[1]);
        UART_Printf("  #define ICM_ACCEL_BIAS_Z_G  (%.4ff)\r\n", result.bias[2]);
        ST_ResetAttitude();
    }
    else
    {
        UART_Printf("Accel: %s; khong doi bias.\r\n", ICM_StatusString(status));
    }
}

static void ST_RunAllTests(void)
{
    SensorProbe_Result_t probe;

    UART_WriteString("\r\nBat dau test... DE BOARD NAM YEN tren mat phang "
                     "(~17 s).\r\n");
    UART_Flush();
    SensorProbe_Run(&probe, 1U);
    ST_RunIcmTests();
    ST_RunBmpTests();
    ST_PrintSummary();
    ST_SetGroundReference();
    ST_ResetAttitude();
}

static void ST_HandleCommand(char command)
{
    switch (command)
    {
        case 'h': case 'H': case '?':
            ST_PrintMenu();
            break;
        case 't': case 'T':
            st_stream = ST_STREAM_NONE;
            ST_RunAllTests();
            ST_PrintMenu();
            break;
        case '1':
            st_stream = ST_STREAM_NONE;
            ST_RunIcmTests();
            ST_ResetAttitude();
            ST_PrintSummary();
            break;
        case '2':
            st_stream = ST_STREAM_NONE;
            ST_RunBmpTests();
            ST_SetGroundReference();
            ST_PrintSummary();
            break;
        case 'i': case 'I':
            st_stream = ST_STREAM_ICM;
            break;
        case 'b': case 'B':
            st_stream = ST_STREAM_BMP;
            break;
        case 'f': case 'F':
            st_stream = ST_STREAM_ATT;
            break;
        case 'a': case 'A':
            st_stream = ST_STREAM_ALL;
            break;
        case 'x': case 'X':
            st_stream = ST_STREAM_NONE;
            UART_WriteString("Dung stream.\r\n");
            break;
        case 'g': case 'G':
            ST_CalibrateGyroCommand();
            break;
        case 'l': case 'L':
            ST_CalibrateAccelCommand();
            break;
        case 'r': case 'R':
            ST_CycleRange();
            break;
        case 'z': case 'Z':
            ST_SetGroundReference();
            break;
        case 'c': case 'C':
            st_csv = (uint8_t)!st_csv;
            if (st_csv != 0U)
            {
                ST_PrintCsvHeader();
                if (st_stream == ST_STREAM_NONE)
                {
                    st_stream = ST_STREAM_ALL;
                }
            }
            break;
        case '+': case '=':
            if (st_stream_period_ms > 20U)
            {
                st_stream_period_ms -= 20U;
            }
            UART_Printf("Chu ky stream %lu ms\r\n",
                        (unsigned long)st_stream_period_ms);
            break;
        case '-': case '_':
            if (st_stream_period_ms < 200U)
            {
                st_stream_period_ms += 20U;
            }
            UART_Printf("Chu ky stream %lu ms\r\n",
                        (unsigned long)st_stream_period_ms);
            break;
        default:
            break;           /* ignore CR/LF and unknown keys */
    }
}

void SensorTest_Run(void)
{
    uint32_t last_imu_us;
    uint32_t last_bmp_ms;
    uint32_t last_baro_sample_ms;
    uint32_t last_stream_ms;
    char command;

    if (Board_Init() == 0U)
    {
        for (;;)
        {
        }
    }
    (void)UART_Init(UART_BAUD_RATE);

    /* Keep the ESC lines at a valid stop pulse while testing sensors. */
    (void)Motor_Init();

    SPIBus_Init();
    Board_DelayMs(100U);
    ST_PrintBanner();
    Alt_Init(&st_alt);
    ST_RunAllTests();
    ST_PrintMenu();

    last_imu_us = Board_GetMicros();
    last_bmp_ms = Board_GetTick();
    last_baro_sample_ms = last_bmp_ms;
    last_stream_ms = last_bmp_ms;

    for (;;)
    {
        uint32_t now_us = Board_GetMicros();
        uint32_t now_ms = Board_GetTick();
        uint32_t imu_period_us = (uint32_t)(1000000.0f / ICM_GetSampleRateHz());

        while (UART_TryReadChar(&command) == UART_OK)
        {
            ST_HandleCommand(command);
            now_us = Board_GetMicros();
            now_ms = Board_GetTick();
            last_imu_us = now_us;
        }

        /* IMU + attitude filter at the sensor output rate. */
        if ((st_icm_ready != 0U) &&
            ((uint32_t)(now_us - last_imu_us) >= imu_period_us))
        {
            float dt = (float)(now_us - last_imu_us) * 1.0e-6f;

            last_imu_us = now_us;
            if (dt > 0.02f)
            {
                dt = 0.02f;
            }
            st_icm_valid = (uint8_t)(ICM_Read(&st_icm) == ICM_OK);
            if (st_icm_valid != 0U)
            {
                AHRS_MapToBody(st_icm.accel_g, st_accel_body);
                AHRS_MapToBody(st_icm.gyro_dps, st_gyro_body);
                if (st_attitude_ready == 0U)
                {
                    float norm = ST_Norm3(st_accel_body);

                    if ((norm > AHRS_ACC_MIN_G) && (norm < AHRS_ACC_MAX_G))
                    {
                        AHRS_Reset(&st_ahrs, st_accel_body);
                        st_attitude_ready = 1U;
                    }
                }
                else
                {
                    AHRS_Update(&st_ahrs, st_gyro_body, st_accel_body, dt);
                    Alt_Predict(&st_alt,
                                AHRS_GetVerticalAccel(&st_ahrs, st_accel_body), dt);
                }
            }
        }

        /* Barometer: poll for new samples. */
        if ((st_bmp_ready != 0U) &&
            ((uint32_t)(now_ms - last_bmp_ms) >= ST_BMP_POLL_MS))
        {
            BMP_Data_t data;

            last_bmp_ms = now_ms;
            if (BMP_Read(&data) == BMP_OK)
            {
                float dt_baro = (float)(now_ms - last_baro_sample_ms) * 1.0e-3f;

                last_baro_sample_ms = now_ms;
                st_bmp = data;
                st_bmp_valid = 1U;
                Alt_Correct(&st_alt,
                            BMP_PressureToAltitude(data.pressure_pa,
                                                   st_ground_pressure_pa),
                            dt_baro);
            }
        }

        if ((st_stream != ST_STREAM_NONE) &&
            ((uint32_t)(now_ms - last_stream_ms) >= st_stream_period_ms))
        {
            last_stream_ms = now_ms;
            if (UART_GetTxFree() > 400U)
            {
                ST_StreamLine();
            }
        }
    }
}

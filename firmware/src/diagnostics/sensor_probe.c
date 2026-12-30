#include "sensor_probe.h"

#include "board.h"
#include "spi_bus_Cfg.h"
#include "uart.h"

#define PROBE_ICM_WHO_AM_I    0x75U
#define PROBE_ICM_PWR_MGMT_1  0x6BU
#define PROBE_ICM_PWR_MGMT_2  0x6CU
#define PROBE_ICM_CONFIG      0x1AU
#define PROBE_BMP_CHIP_ID     0x00U

static uint8_t Probe_IcmRead(uint8_t reg)
{
    uint8_t value = 0xEEU;
    uint8_t dummy;

    SPIBus_Select(SPI_BUS_DEVICE_ICM);
    if (SPIBus_Transfer((uint8_t)(reg | 0x80U), &dummy) != 0U)
    {
        (void)SPIBus_Transfer(0xFFU, &value);
    }
    SPIBus_Deselect(SPI_BUS_DEVICE_ICM);
    return value;
}

static void Probe_IcmWrite(uint8_t reg, uint8_t value)
{
    uint8_t dummy;

    SPIBus_Select(SPI_BUS_DEVICE_ICM);
    (void)SPIBus_Transfer((uint8_t)(reg & 0x7FU), &dummy);
    (void)SPIBus_Transfer(value, &dummy);
    SPIBus_Deselect(SPI_BUS_DEVICE_ICM);
}

static uint8_t Probe_BmpRead(uint8_t reg)
{
    uint8_t value = 0xEEU;
    uint8_t dummy;

    SPIBus_Select(SPI_BUS_DEVICE_BMP);
    if ((SPIBus_Transfer((uint8_t)(reg | 0x80U), &dummy) != 0U) &&
        (SPIBus_Transfer(0xFFU, &dummy) != 0U))
    {
        (void)SPIBus_Transfer(0xFFU, &value);
    }
    SPIBus_Deselect(SPI_BUS_DEVICE_BMP);
    return value;
}

static uint8_t Probe_IcmKnownId(uint8_t id)
{
    return (uint8_t)((id == 0x12U) || (id == 0x70U) || (id == 0xAFU) ||
                     (id == 0x98U) || (id == 0x11U) || (id == 0xACU) ||
                     (id == 0x71U) || (id == 0x73U) || (id == 0x68U));
}

static const char *Probe_IcmIdName(uint8_t id)
{
    switch (id)
    {
        case 0x12U: return "ICM-20602";
        case 0x11U: return "ICM-20600";
        case 0xACU: return "ICM-20601";
        case 0xAFU: return "ICM-20608";
        case 0x98U: return "ICM-20689";
        case 0x70U: return "MPU-6500";
        case 0x71U: return "MPU-9250";
        case 0x73U: return "MPU-9255";
        case 0x68U: return "MPU-6000/6050";
        case 0xFFU: return "MISO muc 1 (khong tra loi)";
        case 0x00U: return "MISO muc 0";
        default:    return "khong ro";
    }
}

static const char *Probe_SpeedName(SPI_BusSpeed_t speed)
{
    return (speed == SPI_BUS_SPEED_VERY_SLOW) ? "281k" : "562k";
}

/* One ICM attempt: reset, then read WHO_AM_I x3 + registers with known
 * reset values. Returns a score (higher = more convincing). */
static uint8_t Probe_IcmTry(SPI_BusMode_t mode, SPI_BusSpeed_t speed,
                            uint8_t verbose, uint8_t *id_out)
{
    uint8_t who[3];
    uint8_t pwr1;
    uint8_t pwr2;
    uint8_t config;
    uint8_t score = 0U;
    uint8_t index;

    SPIBus_SetDeviceRoute(SPI_BUS_DEVICE_ICM, SPI_BUS_PORT_SPI1, mode);
    SPIBus_PulseChipSelect(SPI_BUS_DEVICE_ICM);
    SPIBus_SetSpeed(speed);
    Probe_IcmWrite(PROBE_ICM_PWR_MGMT_1, 0x80U);      /* device reset */
    Board_DelayMs(100U);
    SPIBus_SetSpeed(speed);
    for (index = 0U; index < 3U; index++)
    {
        who[index] = Probe_IcmRead(PROBE_ICM_WHO_AM_I);
    }
    pwr1 = Probe_IcmRead(PROBE_ICM_PWR_MGMT_1);
    pwr2 = Probe_IcmRead(PROBE_ICM_PWR_MGMT_2);
    config = Probe_IcmRead(PROBE_ICM_CONFIG);

    if ((who[0] == who[1]) && (who[1] == who[2]) &&
        (who[0] != 0x00U) && (who[0] != 0xFFU))
    {
        score += 1U;
    }
    if (pwr1 == 0x41U)      /* reset value of PWR_MGMT_1 (sleep + auto clk) */
    {
        score += 2U;
    }
    if ((score & 1U) && Probe_IcmKnownId(who[0]))
    {
        score += 4U;
    }

    if (verbose != 0U)
    {
        UART_Printf("  ICM  SPI1 mode %u %s | WHO_AM_I %02X %02X %02X (%s) | "
                    "PWR1=%02X(41) PWR2=%02X(00) CFG=%02X\r\n",
                    (unsigned)mode, Probe_SpeedName(speed),
                    who[0], who[1], who[2], Probe_IcmIdName(who[0]),
                    pwr1, pwr2, config);
    }
    *id_out = who[0];
    return score;
}

static uint8_t Probe_BmpTry(SPI_BusPort_t port, SPI_BusMode_t mode,
                            uint8_t verbose, uint8_t *id_out)
{
    uint8_t first;
    uint8_t second;
    uint8_t found;

    SPIBus_SetDeviceRoute(SPI_BUS_DEVICE_BMP, port, mode);
    SPIBus_PulseChipSelect(SPI_BUS_DEVICE_BMP);
    SPIBus_SetSpeed(SPI_BUS_SPEED_SLOW);
    (void)Probe_BmpRead(PROBE_BMP_CHIP_ID);            /* dummy access */
    first = Probe_BmpRead(PROBE_BMP_CHIP_ID);
    second = Probe_BmpRead(PROBE_BMP_CHIP_ID);
    found = (uint8_t)((first == second) &&
                      ((first == 0x50U) || (first == 0x60U)));

    if (verbose != 0U)
    {
        UART_Printf("  BMP  %s mode %u      | CHIP_ID %02X %02X %s\r\n",
                    (port == SPI_BUS_PORT_SPI2) ?
                        "SPI2 (PB13/PB14/PB15)" : "SPI1 (PA5/PA6/PA7)  ",
                    (unsigned)mode, first, second,
                    (found != 0U) ? "<= TIM THAY" : "");
    }
    *id_out = first;
    return found;
}

void SensorProbe_Run(SensorProbe_Result_t *result, uint8_t verbose)
{
    static const SPI_BusMode_t modes[2] = {SPI_BUS_MODE_3, SPI_BUS_MODE_0};
    static const SPI_BusPort_t ports[2] = {SPI_BUS_BMP_DEFAULT_PORT,
        (SPI_BUS_BMP_DEFAULT_PORT == SPI_BUS_PORT_SPI1) ?
            SPI_BUS_PORT_SPI2 : SPI_BUS_PORT_SPI1};
    uint8_t best_score = 0U;
    uint8_t best_id = 0xFFU;
    SPI_BusMode_t best_mode = SPI_BUS_ICM_DEFAULT_MODE;
    uint8_t id;
    uint8_t score;
    uint8_t m;
    uint8_t p;

    SPIBus_Init();
    if (verbose != 0U)
    {
        UART_WriteString("\r\n############ SPI SCAN (do cach dau day) ############\r\n");
    }

    /* ---- ICM-20602: always on SPI1 per the schematic ---- */
    for (m = 0U; m < 2U; m++)
    {
        score = Probe_IcmTry(modes[m], SPI_BUS_SPEED_SLOW, verbose, &id);
        if (score > best_score)
        {
            best_score = score;
            best_id = id;
            best_mode = modes[m];
        }
        score = Probe_IcmTry(modes[m], SPI_BUS_SPEED_VERY_SLOW, verbose, &id);
        if (score > best_score)
        {
            best_score = score;
            best_id = id;
            best_mode = modes[m];
        }
    }
    result->icm_found = (uint8_t)(best_score >= 4U);
    result->icm_id = best_id;
    result->icm_mode = best_mode;
    SPIBus_SetDeviceRoute(SPI_BUS_DEVICE_ICM, SPI_BUS_PORT_SPI1, best_mode);
    SPIBus_PulseChipSelect(SPI_BUS_DEVICE_ICM);

    /* ---- BMP388: SPI1 (schematic) or SPI2 (older wiring) ---- */
    result->bmp_found = 0U;
    result->bmp_id = 0xFFU;
    result->bmp_port = SPI_BUS_BMP_DEFAULT_PORT;
    result->bmp_mode = SPI_BUS_BMP_DEFAULT_MODE;
    for (p = 0U; (p < 2U) && (result->bmp_found == 0U); p++)
    {
        for (m = 0U; (m < 2U) && (result->bmp_found == 0U); m++)
        {
            if (Probe_BmpTry(ports[p], modes[m], verbose, &id) != 0U)
            {
                result->bmp_found = 1U;
                result->bmp_port = ports[p];
                result->bmp_mode = modes[m];
            }
            if ((result->bmp_id == 0xFFU) || (id != 0xFFU))
            {
                result->bmp_id = id;
            }
        }
    }
    SPIBus_SetDeviceRoute(SPI_BUS_DEVICE_BMP, result->bmp_port,
                          result->bmp_mode);
    SPIBus_PulseChipSelect(SPI_BUS_DEVICE_BMP);
    SPIBus_SetSpeed(SPI_BUS_SPEED_SLOW);

    if (verbose == 0U)
    {
        return;
    }

    UART_Printf("  => ICM: SPI1 mode %u, WHO_AM_I=0x%02X (%s)%s\r\n",
                (unsigned)result->icm_mode, result->icm_id,
                Probe_IcmIdName(result->icm_id),
                (result->icm_found != 0U) ? "" : "  <<< CHUA NHAN DUOC CHIP");
    if ((result->icm_found == 0U) && (best_score >= 1U))
    {
        UART_WriteString("     ID doc on dinh nhung khong phai ma InvenSense da "
                         "biet.\r\n"
                         "     Neu PWR1=41 thi SPI dang thong -> chip khac loai/"
                         "hang nhai (xem chu in tren chip).\r\n"
                         "     Neu PWR1 khac 41 va gia tri doi giua 2 toc do -> "
                         "nhieu day: rut ngan day, noi GND chung, them\r\n"
                         "     dien tro 33-100 ohm noi tiep SCK/MOSI.\r\n");
    }
    else if (best_score == 0U)
    {
        UART_WriteString("     Khong co phan hoi: kiem tra nguon 3V3/GND, "
                         "CS->PB12, SDO->PA6, SCL->PA5, SDA->PA7.\r\n");
    }

    if (result->bmp_found != 0U)
    {
        UART_Printf("  => BMP: %s mode %u, CHIP_ID=0x%02X\r\n",
                    (result->bmp_port == SPI_BUS_PORT_SPI2) ? "SPI2" : "SPI1",
                    (unsigned)result->bmp_mode, result->bmp_id);
    }
    else
    {
        UART_Printf("  => BMP: KHONG TIM THAY tren SPI1/SPI2 (CHIP_ID 0x%02X)\r\n"
                    "     Kiem tra: VIN=3V3, GND, CS->PB0, SDO->PA6 (hoac PB14),\r\n"
                    "     SCK->PA5 (hoac PB13), SDI->PA7 (hoac PB15). "
                    "Khong dung chan 3Vo lam nguon vao.\r\n",
                    result->bmp_id);
    }

    if ((result->icm_mode != SPI_BUS_ICM_DEFAULT_MODE) ||
        ((result->bmp_found != 0U) &&
         ((result->bmp_port != SPI_BUS_BMP_DEFAULT_PORT) ||
          (result->bmp_mode != SPI_BUS_BMP_DEFAULT_MODE))))
    {
        UART_WriteString("  FLIGHT cung tu do SPI khi khoi dong. "
                         "Neu can doi mac dinh, sua trong spi_bus_Cfg.h:\r\n");
        UART_Printf("    #define SPI_BUS_ICM_DEFAULT_MODE  SPI_BUS_MODE_%u\r\n",
                    (unsigned)result->icm_mode);
        if (result->bmp_found != 0U)
        {
            UART_Printf("    #define SPI_BUS_BMP_DEFAULT_PORT  SPI_BUS_PORT_SPI%u\r\n"
                        "    #define SPI_BUS_BMP_DEFAULT_MODE  SPI_BUS_MODE_%u\r\n",
                        (result->bmp_port == SPI_BUS_PORT_SPI2) ? 2U : 1U,
                        (unsigned)result->bmp_mode);
        }
    }
    UART_Flush();
}

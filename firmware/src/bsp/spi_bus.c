#include "spi_bus.h"

#include "board.h"
#include "spi_bus_Cfg.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_spi.h"

typedef struct
{
    SPI_BusPort_t port;
    SPI_BusMode_t mode;
} SPI_BusRoute_t;

static uint8_t spi_bus_initialized;
static SPI_BusRoute_t spi_bus_route[SPI_BUS_DEVICE_COUNT];
static SPI_BusSpeed_t spi_bus_speed = SPI_BUS_SPEED_SLOW;
static SPI_TypeDef *spi_bus_active = SPI1;

static SPI_TypeDef *SPIBus_Peripheral(SPI_BusPort_t port)
{
    return (port == SPI_BUS_PORT_SPI2) ? SPI2 : SPI1;
}

static uint16_t SPIBus_PinOf(SPI_BusDevice_t device)
{
    if (device == SPI_BUS_DEVICE_NRF24)
    {
        return GPIO_Pin_9;
    }
    return (device == SPI_BUS_DEVICE_BMP) ? GPIO_Pin_0 : GPIO_Pin_12;
}

static void SPIBus_SetChipSelect(SPI_BusDevice_t device, uint8_t high)
{
    GPIO_WriteBit(GPIOB, SPIBus_PinOf(device),
                  (high != 0U) ? Bit_SET : Bit_RESET);
}

static void SPIBus_WaitNotBusy(SPI_TypeDef *spi)
{
    uint32_t timeout = SPI_BUS_TIMEOUT;

    while ((SPI_I2S_GetFlagStatus(spi, SPI_I2S_FLAG_BSY) == SET) &&
           (timeout > 0U))
    {
        timeout--;
    }
}

/* BR bits for a speed on a port (SPI2 runs from the 2x slower APB1). */
static uint16_t SPIBus_Prescaler(SPI_BusPort_t port, SPI_BusSpeed_t speed)
{
    uint16_t prescaler;

    switch (speed)
    {
        case SPI_BUS_SPEED_FAST:
            prescaler = (uint16_t)SPI_BUS_FAST_PRESCALER;
            break;
        case SPI_BUS_SPEED_VERY_SLOW:
            prescaler = (uint16_t)SPI_BUS_VERY_SLOW_PRESCALER;
            break;
        default:
            prescaler = (uint16_t)SPI_BUS_SLOW_PRESCALER;
            break;
    }
    if ((port == SPI_BUS_PORT_SPI2) && (prescaler >= 0x0008U))
    {
        prescaler = (uint16_t)(prescaler - 0x0008U);
    }
    return prescaler;
}

/* Apply clock mode + speed while every CS is high. */
static void SPIBus_Configure(SPI_TypeDef *spi, SPI_BusMode_t mode,
                             uint16_t prescaler)
{
    uint16_t wanted = prescaler;
    uint16_t mask = (uint16_t)(SPI_CR1_BR | SPI_CR1_CPOL | SPI_CR1_CPHA);

    if (mode == SPI_BUS_MODE_3)
    {
        wanted |= (uint16_t)(SPI_CR1_CPOL | SPI_CR1_CPHA);
    }
    if ((spi->CR1 & mask) == wanted)
    {
        return;
    }

    SPIBus_WaitNotBusy(spi);
    SPI_Cmd(spi, DISABLE);
    spi->CR1 = (uint16_t)((spi->CR1 & (uint16_t)~mask) | wanted);
    SPI_Cmd(spi, ENABLE);
}

static void SPIBus_InitPeripheral(SPI_TypeDef *spi)
{
    SPI_InitTypeDef init;

    SPI_StructInit(&init);
    init.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    init.SPI_Mode = SPI_Mode_Master;
    init.SPI_DataSize = SPI_DataSize_8b;
    init.SPI_CPOL = SPI_CPOL_High;
    init.SPI_CPHA = SPI_CPHA_2Edge;
    init.SPI_NSS = SPI_NSS_Soft;
    init.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_256;
    init.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_Init(spi, &init);
    SPI_Cmd(spi, ENABLE);
}

void SPIBus_Init(void)
{
    GPIO_InitTypeDef gpio;

    if (spi_bus_initialized != 0U)
    {
        return;
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_SPI1,
                           ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);

    /* Start with all chip selects high and radio CE low (PB8). */
    GPIO_SetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_9 | GPIO_Pin_12);
    GPIO_ResetBits(GPIOB, GPIO_Pin_8);
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_12;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &gpio);

    /* SPI1: PA5 SCK, PA7 MOSI, PA6 MISO (pull-up: reads 0xFF if open). */
    gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    /* SPI2: PB13 SCK, PB15 MOSI, PB14 MISO. */
    gpio.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_14;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);

    SPIBus_InitPeripheral(SPI1);
    SPIBus_InitPeripheral(SPI2);

    spi_bus_route[SPI_BUS_DEVICE_ICM].port = SPI_BUS_ICM_DEFAULT_PORT;
    spi_bus_route[SPI_BUS_DEVICE_ICM].mode = SPI_BUS_ICM_DEFAULT_MODE;
    spi_bus_route[SPI_BUS_DEVICE_BMP].port = SPI_BUS_BMP_DEFAULT_PORT;
    spi_bus_route[SPI_BUS_DEVICE_BMP].mode = SPI_BUS_BMP_DEFAULT_MODE;
    spi_bus_route[SPI_BUS_DEVICE_NRF24].port = SPI_BUS_PORT_SPI2;
    spi_bus_route[SPI_BUS_DEVICE_NRF24].mode = SPI_BUS_MODE_0;
    spi_bus_initialized = 1U;

    /*
     * BMP388 and ICM-20602 power up in I2C mode. A falling edge on CS latches
     * the SPI interface (until the next power-on).
     */
    Board_DelayMs(5U);
    SPIBus_PulseChipSelect(SPI_BUS_DEVICE_BMP);
    SPIBus_PulseChipSelect(SPI_BUS_DEVICE_ICM);
}

void SPIBus_SetRadioEnable(uint8_t enable)
{
    GPIO_WriteBit(GPIOB, GPIO_Pin_8, (enable != 0U) ? Bit_SET : Bit_RESET);
}

void SPIBus_SetDeviceRoute(SPI_BusDevice_t device, SPI_BusPort_t port,
                           SPI_BusMode_t mode)
{
    if (device >= SPI_BUS_DEVICE_COUNT)
    {
        return;
    }
    spi_bus_route[device].port = port;
    spi_bus_route[device].mode = mode;
}

SPI_BusPort_t SPIBus_GetDevicePort(SPI_BusDevice_t device)
{
    return spi_bus_route[device].port;
}

SPI_BusMode_t SPIBus_GetDeviceMode(SPI_BusDevice_t device)
{
    return spi_bus_route[device].mode;
}

void SPIBus_PulseChipSelect(SPI_BusDevice_t device)
{
    SPI_BusRoute_t route = spi_bus_route[device];

    /* Set the idle clock level of this device's mode before the CS edge. */
    SPIBus_Configure(SPIBus_Peripheral(route.port), route.mode,
                     SPIBus_Prescaler(route.port, SPI_BUS_SPEED_SLOW));
    Board_DelayUs(10U);
    SPIBus_SetChipSelect(device, 0U);
    Board_DelayUs(10U);
    SPIBus_SetChipSelect(device, 1U);
    Board_DelayUs(10U);
}

void SPIBus_SetSpeed(SPI_BusSpeed_t speed)
{
    spi_bus_speed = speed;
}

uint32_t SPIBus_GetSpeedHz(SPI_BusSpeed_t speed)
{
    RCC_ClocksTypeDef clocks;
    uint16_t prescaler = SPIBus_Prescaler(SPI_BUS_PORT_SPI1, speed);

    RCC_GetClocksFreq(&clocks);
    /* BR[2:0] = n  ->  fPCLK / 2^(n+1) */
    return clocks.PCLK2_Frequency >> (((prescaler >> 3) & 0x07U) + 1U);
}

void SPIBus_Select(SPI_BusDevice_t device)
{
    SPI_BusRoute_t route = spi_bus_route[device];

    spi_bus_active = SPIBus_Peripheral(route.port);
    SPIBus_Configure(spi_bus_active, route.mode,
                     SPIBus_Prescaler(route.port, spi_bus_speed));

    /* Drop any stale byte left by an aborted transfer. */
    if (SPI_I2S_GetFlagStatus(spi_bus_active, SPI_I2S_FLAG_RXNE) == SET)
    {
        (void)SPI_I2S_ReceiveData(spi_bus_active);
    }
    SPIBus_SetChipSelect(device, 0U);
}

void SPIBus_Deselect(SPI_BusDevice_t device)
{
    SPIBus_WaitNotBusy(spi_bus_active);
    SPIBus_SetChipSelect(device, 1U);
}

uint8_t SPIBus_Transfer(uint8_t tx_data, uint8_t *rx_data)
{
    uint32_t timeout = SPI_BUS_TIMEOUT;

    if (rx_data == 0)
    {
        return 0U;
    }

    while ((SPI_I2S_GetFlagStatus(spi_bus_active, SPI_I2S_FLAG_TXE) == RESET) &&
           (timeout > 0U))
    {
        timeout--;
    }
    if (SPI_I2S_GetFlagStatus(spi_bus_active, SPI_I2S_FLAG_TXE) == RESET)
    {
        return 0U;
    }

    SPI_I2S_SendData(spi_bus_active, tx_data);
    timeout = SPI_BUS_TIMEOUT;

    while ((SPI_I2S_GetFlagStatus(spi_bus_active, SPI_I2S_FLAG_RXNE) == RESET) &&
           (timeout > 0U))
    {
        timeout--;
    }
    if (SPI_I2S_GetFlagStatus(spi_bus_active, SPI_I2S_FLAG_RXNE) == RESET)
    {
        return 0U;
    }

    *rx_data = (uint8_t)SPI_I2S_ReceiveData(spi_bus_active);
    return 1U;
}

static uint8_t SPIBus_WaitTimed(SPI_TypeDef *spi, uint16_t flag, FlagStatus want,
                                uint32_t start, uint32_t timeout_us)
{
    while ((uint32_t)(Board_GetMicros() - start) < timeout_us)
    {
        if (SPI_I2S_GetFlagStatus(spi, flag) == want)
        {
            return 1U;
        }
    }
    return 0U;
}

uint8_t SPIBus_ExchangeTimed(SPI_BusDevice_t device, const uint8_t *tx, uint8_t *rx,
                             uint8_t count, uint32_t timeout_us)
{
    SPI_BusRoute_t route;
    SPI_TypeDef *spi;
    uint32_t start;
    uint8_t ok = 1U;
    uint8_t i;

    if ((spi_bus_initialized == 0U) || (device >= SPI_BUS_DEVICE_COUNT) ||
        (tx == 0) || (rx == 0) || (count == 0U))
    {
        return 0U;
    }
    route = spi_bus_route[device];
    spi = SPIBus_Peripheral(route.port);
    start = Board_GetMicros();
    if (SPIBus_WaitTimed(spi, SPI_I2S_FLAG_BSY, RESET, start, timeout_us) == 0U)
    {
        return 0U;
    }
    SPIBus_Configure(spi, route.mode, SPIBus_Prescaler(route.port, SPI_BUS_SPEED_FAST));
    /* Read DR then SR to clear stale RXNE/OVR after any timeout. */
    (void)SPI_I2S_ReceiveData(spi);
    (void)spi->SR;
    SPIBus_SetChipSelect(device, 0U);
    for (i = 0U; i < count; i++)
    {
        if (SPIBus_WaitTimed(spi, SPI_I2S_FLAG_TXE, SET, start, timeout_us) == 0U)
        {
            ok = 0U;
            break;
        }
        SPI_I2S_SendData(spi, tx[i]);
        if (SPIBus_WaitTimed(spi, SPI_I2S_FLAG_RXNE, SET, start, timeout_us) == 0U)
        {
            ok = 0U;
            break;
        }
        rx[i] = (uint8_t)SPI_I2S_ReceiveData(spi);
    }
    if (SPIBus_WaitTimed(spi, SPI_I2S_FLAG_BSY, RESET, start, timeout_us) == 0U)
    {
        ok = 0U;
    }
    SPIBus_SetChipSelect(device, 1U);
    return ok;
}

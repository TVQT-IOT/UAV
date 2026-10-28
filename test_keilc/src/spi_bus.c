#include "spi_bus.h"

#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_spi.h"

#define SPI_BUS_TIMEOUT 100000UL

static uint8_t spi_bus_initialized;

static void SPIBus_SetChipSelect(SPI_BusDevice_t device, uint8_t high)
{
    uint16_t pin;
    BitAction level;

    if (device == SPI_BUS_DEVICE_BMP)
    {
        pin = GPIO_Pin_0;
    }
    else
    {
        pin = GPIO_Pin_12;
    }

    if (high != 0U)
    {
        level = Bit_SET;
    }
    else
    {
        level = Bit_RESET;
    }

    GPIO_WriteBit(GPIOB, pin, level);
}

void SPIBus_Init(void)
{
    GPIO_InitTypeDef gpio;
    SPI_InitTypeDef spi;

    if (spi_bus_initialized != 0U)
    {
        return;
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_SPI1,
                           ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_12;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &gpio);
    GPIO_SetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_12);

    SPI_StructInit(&spi);
    spi.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_DataSize = SPI_DataSize_8b;
    spi.SPI_CPOL = SPI_CPOL_Low;
    spi.SPI_CPHA = SPI_CPHA_1Edge;
    spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_64;
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);

    spi_bus_initialized = 1U;
}

void SPIBus_Select(SPI_BusDevice_t device)
{
    SPIBus_SetChipSelect(device, 0U);
}

void SPIBus_Deselect(SPI_BusDevice_t device)
{
    uint32_t timeout = SPI_BUS_TIMEOUT;

    while ((SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) == SET) &&
           (timeout > 0U))
    {
        timeout--;
    }

    SPIBus_SetChipSelect(device, 1U);
}

uint8_t SPIBus_Transfer(uint8_t tx_data, uint8_t *rx_data)
{
    uint32_t timeout = SPI_BUS_TIMEOUT;

    if (rx_data == 0)
    {
        return 0U;
    }

    while ((SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET) &&
           (timeout > 0U))
    {
        timeout--;
    }
    if (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET)
    {
        return 0U;
    }

    SPI_I2S_SendData(SPI1, tx_data);
    timeout = SPI_BUS_TIMEOUT;

    while ((SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET) &&
           (timeout > 0U))
    {
        timeout--;
    }
    if (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
    {
        return 0U;
    }

    *rx_data = (uint8_t)SPI_I2S_ReceiveData(SPI1);
    return 1U;
}

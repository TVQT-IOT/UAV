#ifndef SPI_BUS_H
#define SPI_BUS_H

#include <stdint.h>

typedef enum
{
    SPI_BUS_DEVICE_BMP = 0,
    SPI_BUS_DEVICE_ICM = 1,
    SPI_BUS_DEVICE_NRF24 = 2,
    SPI_BUS_DEVICE_COUNT
} SPI_BusDevice_t;

typedef enum
{
    SPI_BUS_SPEED_SLOW = 0,
    SPI_BUS_SPEED_FAST,
    SPI_BUS_SPEED_VERY_SLOW
} SPI_BusSpeed_t;

typedef enum
{
    SPI_BUS_PORT_SPI1 = 0,       /* PA5 SCK, PA6 MISO, PA7 MOSI    */
    SPI_BUS_PORT_SPI2 = 1        /* PB13 SCK, PB14 MISO, PB15 MOSI */
} SPI_BusPort_t;

typedef enum
{
    SPI_BUS_MODE_0 = 0,
    SPI_BUS_MODE_3 = 3
} SPI_BusMode_t;

void SPIBus_Init(void);
void SPIBus_SetRadioEnable(uint8_t enable);

/* Which SPI peripheral / clock mode a device uses. */
void SPIBus_SetDeviceRoute(SPI_BusDevice_t device, SPI_BusPort_t port,
                           SPI_BusMode_t mode);
SPI_BusPort_t SPIBus_GetDevicePort(SPI_BusDevice_t device);
SPI_BusMode_t SPIBus_GetDeviceMode(SPI_BusDevice_t device);
/* Pulse CS low once (latches SPI interface on sensors that boot in I2C). */
void SPIBus_PulseChipSelect(SPI_BusDevice_t device);

/* Speed used by the next SPIBus_Select(). */
void SPIBus_SetSpeed(SPI_BusSpeed_t speed);
uint32_t SPIBus_GetSpeedHz(SPI_BusSpeed_t speed);

void SPIBus_Select(SPI_BusDevice_t device);
void SPIBus_Deselect(SPI_BusDevice_t device);
uint8_t SPIBus_Transfer(uint8_t tx_data, uint8_t *rx_data);
/* Whole transaction deadline; thread mode only, always releases CS on failure. */
uint8_t SPIBus_ExchangeTimed(SPI_BusDevice_t device, const uint8_t *tx, uint8_t *rx,
                             uint8_t count, uint32_t timeout_us);

#endif

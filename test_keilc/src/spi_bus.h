#ifndef SPI_BUS_H
#define SPI_BUS_H

#include <stdint.h>

typedef enum
{
    SPI_BUS_DEVICE_BMP = 0,
    SPI_BUS_DEVICE_ICM = 1
} SPI_BusDevice_t;

void SPIBus_Init(void);
void SPIBus_Select(SPI_BusDevice_t device);
void SPIBus_Deselect(SPI_BusDevice_t device);
uint8_t SPIBus_Transfer(uint8_t tx_data, uint8_t *rx_data);

#endif

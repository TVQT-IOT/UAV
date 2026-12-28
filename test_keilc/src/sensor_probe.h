#ifndef SENSOR_PROBE_H
#define SENSOR_PROBE_H

#include <stdint.h>

#include "spi_bus.h"

typedef struct
{
    uint8_t icm_found;          /* WHO_AM_I is a known InvenSense id     */
    uint8_t icm_id;
    SPI_BusMode_t icm_mode;
    uint8_t bmp_found;          /* CHIP_ID 0x50 (BMP388) / 0x60 (BMP390) */
    uint8_t bmp_id;
    SPI_BusPort_t bmp_port;
    SPI_BusMode_t bmp_mode;
} SensorProbe_Result_t;

/*
 * Try every SPI mode (and SPI1/SPI2 for the BMP), print a diagnostic table
 * when verbose, and route each sensor to the combination that answers.
 */
void SensorProbe_Run(SensorProbe_Result_t *result, uint8_t verbose);

#endif

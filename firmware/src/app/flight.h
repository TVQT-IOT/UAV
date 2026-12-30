#ifndef FLIGHT_H
#define FLIGHT_H

#include <stdint.h>

/* Keil watch variables. None of the preview pulses are sent to the ESC. */
typedef struct
{
    uint8_t phase;
    uint8_t link_ok;
    uint8_t imu_ok;
    uint8_t height_ok;
    float roll_deg;
    float pitch_deg;
    float height_m;
    float height_reference_m;
    uint16_t preview_us[4];
} FlightMonitor_t;

extern volatile FlightMonitor_t flight_monitor;

/* One-button nRF24L01 flight preview. Motor output remains at STOP. */
void Flight_Run(void);

#endif

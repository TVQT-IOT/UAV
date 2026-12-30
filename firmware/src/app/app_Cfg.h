#ifndef APP_CFG_H
#define APP_CFG_H

/* NRF_RX uses the flight PWM profile. Keil selects RX or TX by target;
 * the UART and diagnostic applications are not part of either build. */
#define APP_MODE_SENSOR_TEST  1
#define APP_MODE_MOTOR_BENCH  2
#define APP_MODE_FLIGHT       3

#ifndef APP_MODE
#define APP_MODE              APP_MODE_FLIGHT
#endif

#endif

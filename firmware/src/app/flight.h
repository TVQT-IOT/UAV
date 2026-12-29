#ifndef FLIGHT_H
#define FLIGHT_H

/*
 * Attitude stabilisation (Mahony filter + cascaded angle/rate PID + quad-X
 * mixer) controlled over UART. Never returns.
 */
void Flight_Run(void);

#endif

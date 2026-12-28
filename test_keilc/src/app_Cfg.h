#ifndef APP_CFG_H
#define APP_CFG_H

/*
 * Chon che do firmware truoc khi Build/nap (chi doi 1 dong APP_MODE):
 *
 *   APP_MODE_SENSOR_TEST : Kiem tra toan bo chuc nang ICM-20602 + BMP388,
 *                          xuat ket qua ra Hercules (115200 8-N-1).
 *                          Motor luon giu 1000 us (dung).
 *   APP_MODE_MOTOR_BENCH : Chuong trinh thu motor/ESC cu (lenh a/s/1-4/+/-/0).
 *   APP_MODE_FLIGHT      : Bo dieu khien can bang (Mahony + PID tang).
 *                          THAO CANH khi thu lan dau.
 */
#define APP_MODE_SENSOR_TEST  1
#define APP_MODE_MOTOR_BENCH  2
#define APP_MODE_FLIGHT       3

#define APP_MODE              APP_MODE_SENSOR_TEST

#endif

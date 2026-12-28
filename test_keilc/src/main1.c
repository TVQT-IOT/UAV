#include "app_Cfg.h"

#if (APP_MODE == APP_MODE_SENSOR_TEST)
#include "sensor_test.h"
#elif (APP_MODE == APP_MODE_MOTOR_BENCH)
#include "motor_bench.h"
#elif (APP_MODE == APP_MODE_FLIGHT)
#include "flight.h"
#else
#error Unknown APP_MODE (see app_Cfg.h)
#endif

/*
 * main1.c: chuong trinh TEST (nap de kiem tra). Chon che do trong app_Cfg.h.
 * main.c de trong cho code chinh: khi dung main.c, trong Keil bo main1.c ra
 * khoi build va them main.c vao (chi duoc co 1 ham main).
 */
int main(void)
{
#if (APP_MODE == APP_MODE_SENSOR_TEST)
    SensorTest_Run();
#elif (APP_MODE == APP_MODE_MOTOR_BENCH)
    MotorBench_Run();
#else
    Flight_Run();
#endif

    for (;;)
    {
    }
}

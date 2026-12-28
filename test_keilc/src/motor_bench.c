#include <stdint.h>

#include "board.h"
#include "bmp.h"
#include "icm.h"
#include "motor.h"
#include "motor_Cfg.h"
#include "motor_bench.h"
#include "uart.h"
#include "uart_Cfg.h"

/*
 * APP_MODE_MOTOR_BENCH: chuong trinh thu motor/ESC (giu nguyen tu main1.c).
 * Lenh qua UART: a / s / 1-4 / + / - / 0 / phim cach (xem DOCS.md muc 6).
 */

/* Enable components for bench testing (keep propellers REMOVED!) */
#define TEST_ICM   0
#define TEST_BMP   0
#define TEST_MOTOR 1
#define TEST_UART  1

/* Keep bench testing within a conservative PWM pulse range. */
#define BENCH_SAFE_MIN_PULSE_US     MOTOR_PWM_MIN_PULSE_US
#define BENCH_SAFE_MAX_PULSE_US     2000U
#define BENCH_SAFE_STEP_US          10U

#if (BENCH_SAFE_MAX_PULSE_US < BENCH_SAFE_MIN_PULSE_US) || \
    (BENCH_SAFE_MAX_PULSE_US > MOTOR_PWM_MAX_PULSE_US)
#error Bench pulse limits must fit the motor driver's PWM range
#endif

/* Non-blocking task polling intervals */
#define BENCH_ICM_INTERVAL_MS       10U
#define BENCH_BMP_INTERVAL_MS       40U
#define BENCH_TELEMETRY_INTERVAL_MS 250U

#if TEST_ICM
ICM_Data_t g_icm_data;
volatile uint8_t g_icm_status = ICM_ERR_NOT_INITIALIZED;
volatile uint8_t g_icm_initialized;
#endif

#if TEST_BMP
BMP_Data_t g_bmp_data;
volatile uint8_t g_bmp_status = BMP_ERR_NOT_INITIALIZED;
volatile uint8_t g_bmp_initialized;
#endif

#if TEST_MOTOR
volatile uint8_t g_motor_status = MOTOR_ERR_NOT_INITIALIZED;
volatile uint8_t g_motor_initialized;
static uint16_t g_motor_target_pulse_us[MOTOR_COUNT] =
{
    MOTOR_PWM_STOP_PULSE_US,
    MOTOR_PWM_STOP_PULSE_US,
    MOTOR_PWM_STOP_PULSE_US,
    MOTOR_PWM_STOP_PULSE_US
};
static const uint16_t g_motor_all_start_pulse_us[MOTOR_COUNT] =
{
    MOTOR_BENCH_M1_START_PULSE_US,
    MOTOR_BENCH_M2_START_PULSE_US,
    MOTOR_BENCH_M3_START_PULSE_US,
    MOTOR_BENCH_M4_START_PULSE_US
};
static Motor_Channel_t g_motor_selected_channel = MOTOR_CH1;
static uint8_t g_motor_test_all;
static uint8_t g_motor_all_started;
static uint16_t g_motor_all_offset_us;
#endif

#if TEST_UART
volatile uint8_t g_uart_status = UART_ERR_NOT_INITIALIZED;
#endif

#if TEST_MOTOR
static void Motor_EmergencyStopAll(void)
{
    uint8_t channel;

    Motor_Stop();
    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        g_motor_target_pulse_us[channel] = MOTOR_PWM_STOP_PULSE_US;
    }
    g_motor_all_started = 0U;
    g_motor_all_offset_us = 0U;
}
#endif

#if TEST_UART
#if TEST_ICM || TEST_BMP || TEST_MOTOR
static UART_Status_t UART_WriteComponentStatus(const char *name,
                                               uint8_t initialized,
                                               uint8_t status)
{
    UART_Status_t result;

    result = UART_WriteString(name);
    if (result != UART_OK)
    {
        return result;
    }
    result = UART_WriteString(":");
    if (result != UART_OK)
    {
        return result;
    }

    if (initialized == 0U)
    {
        result = UART_WriteString("INIT_ERR_");
        if (result == UART_OK)
        {
            result = UART_WriteUInt32(status);
        }
        return result;
    }
    if (status == 0U)
    {
        return UART_WriteString("OK");
    }

    result = UART_WriteString("E");
    if (result == UART_OK)
    {
        result = UART_WriteUInt32(status);
    }
    return result;
}
#endif

#if TEST_MOTOR
static void UART_ProcessMotorCommand(char command)
{
    uint16_t target_pulse_us;
    uint8_t channel;
    uint8_t start_pulse_immediately;

    if (g_motor_initialized == 0U)
    {
        return;
    }
    start_pulse_immediately = 0U;

    /* '0' or Spacebar triggers instant motor cut */
    if ((command == '0') || (command == ' '))
    {
        Motor_EmergencyStopAll();
        g_motor_status = MOTOR_OK;
        return;
    }

    if (command == 'a')
    {
        Motor_EmergencyStopAll();
        g_motor_test_all = 1U;
        g_motor_status = MOTOR_OK;
        return;
    }

    if (command == 's')
    {
        Motor_EmergencyStopAll();
        g_motor_test_all = 0U;
        g_motor_status = MOTOR_OK;
        return;
    }

    if ((command >= '1') && (command <= '4'))
    {
        Motor_EmergencyStopAll();
        g_motor_test_all = 0U;
        g_motor_selected_channel = (Motor_Channel_t)(command - '1');
        g_motor_status = MOTOR_OK;
        return;
    }

    if (g_motor_test_all != 0U)
    {
        uint16_t max_offset_us =
            (uint16_t)(BENCH_SAFE_MAX_PULSE_US -
                       g_motor_all_start_pulse_us[MOTOR_CH4]);

        if ((command == '+') || (command == '='))
        {
            if (g_motor_all_started == 0U)
            {
                g_motor_all_offset_us = 0U;
                g_motor_all_started = 1U;
                start_pulse_immediately = 1U;
            }
            else if (g_motor_all_offset_us < max_offset_us)
            {
                uint16_t remaining =
                    (uint16_t)(max_offset_us - g_motor_all_offset_us);
                g_motor_all_offset_us +=
                    (remaining < BENCH_SAFE_STEP_US) ?
                    remaining : BENCH_SAFE_STEP_US;
            }
        }
        else if ((command == '-') || (command == '_'))
        {
            if (g_motor_all_started == 0U)
            {
                return;
            }
            if (g_motor_all_offset_us <= BENCH_SAFE_STEP_US)
            {
                Motor_EmergencyStopAll();
                g_motor_status = MOTOR_OK;
                return;
            }
            g_motor_all_offset_us -= BENCH_SAFE_STEP_US;
        }
        else
        {
            return;
        }

        for (channel = 0U; channel < MOTOR_COUNT; channel++)
        {
            target_pulse_us = (uint16_t)(
                g_motor_all_start_pulse_us[channel] +
                g_motor_all_offset_us);
            if (start_pulse_immediately != 0U)
            {
                g_motor_status = (uint8_t)Motor_SetPulseUsImmediate(
                    (Motor_Channel_t)channel, target_pulse_us);
            }
            else
            {
                g_motor_status = (uint8_t)Motor_SetPulseUs(
                    (Motor_Channel_t)channel, target_pulse_us);
            }
            if (g_motor_status != MOTOR_OK)
            {
                return;
            }
            g_motor_target_pulse_us[channel] = target_pulse_us;
        }
        return;
    }

    target_pulse_us = (g_motor_test_all != 0U) ?
        g_motor_target_pulse_us[MOTOR_CH1] :
        g_motor_target_pulse_us[g_motor_selected_channel];

    if ((command == '+') || (command == '='))
    {
        if (target_pulse_us == MOTOR_PWM_STOP_PULSE_US)
        {
            target_pulse_us =
                g_motor_all_start_pulse_us[g_motor_selected_channel];
            start_pulse_immediately = 1U;
        }
        else if (target_pulse_us < BENCH_SAFE_MIN_PULSE_US)
        {
            target_pulse_us = BENCH_SAFE_MIN_PULSE_US;
        }
        else if ((BENCH_SAFE_MAX_PULSE_US - target_pulse_us) <
                 BENCH_SAFE_STEP_US)
        {
            target_pulse_us = BENCH_SAFE_MAX_PULSE_US;
        }
        else
        {
            target_pulse_us += BENCH_SAFE_STEP_US;
        }
    }
    else if ((command == '-') || (command == '_'))
    {
        if (target_pulse_us <= BENCH_SAFE_MIN_PULSE_US)
        {
            target_pulse_us = MOTOR_PWM_STOP_PULSE_US;
        }
        else if ((target_pulse_us - BENCH_SAFE_MIN_PULSE_US) <
                 BENCH_SAFE_STEP_US)
        {
            target_pulse_us = BENCH_SAFE_MIN_PULSE_US;
        }
        else
        {
            target_pulse_us -= BENCH_SAFE_STEP_US;
        }
    }
    else
    {
        return;
    }

    if (start_pulse_immediately != 0U)
    {
        g_motor_status = (uint8_t)Motor_SetPulseUsImmediate(
            g_motor_selected_channel, target_pulse_us);
    }
    else
    {
        g_motor_status = (uint8_t)Motor_SetPulseUs(
            g_motor_selected_channel, target_pulse_us);
    }
    if (g_motor_status == MOTOR_OK)
    {
        g_motor_target_pulse_us[g_motor_selected_channel] = target_pulse_us;
    }
}
#endif

static UART_Status_t UART_WriteTelemetryHeader(void)
{
    UART_Status_t result = UART_OK;

#if TEST_ICM
    result = UART_WriteString(
        "ICM-20602 SPI test | Accel/Gyro theo cau hinh icm_Cfg.h\r\n"
        "Format: tick_ms | status | accel[g]/raw | temp[C]/raw | gyro[dps]/raw\r\n");
#endif
#if TEST_MOTOR
    if (result == UART_OK)
    {
        result = UART_WriteString(
            "Motor bench | lenh: a s 1-4 + - 0/space | PWM 50Hz\r\n"
            "Format: tick_ms | M:status ALL/CHn pulse_us thuc te/muc tieu\r\n");
    }
#endif
    return result;
}

#if TEST_ICM
static UART_Status_t UART_WriteFloatVector(const char *label,
                                          const float values[3])
{
    UART_Status_t result = UART_WriteString(label);
    uint8_t axis;

    for (axis = 0U; (axis < 3U) && (result == UART_OK); axis++)
    {
        if (axis != 0U)
        {
            result = UART_WriteString(",");
        }
        if (result == UART_OK)
        {
            result = UART_WriteFixed(values[axis], 3U);
        }
    }

    if (result == UART_OK)
    {
        result = UART_WriteString(")");
    }
    return result;
}

static UART_Status_t UART_WriteRawVector(const char *label,
                                        const int16_t values[3])
{
    UART_Status_t result = UART_WriteString(label);
    uint8_t axis;

    for (axis = 0U; (axis < 3U) && (result == UART_OK); axis++)
    {
        if (axis != 0U)
        {
            result = UART_WriteString(",");
        }
        if (result == UART_OK)
        {
            result = UART_WriteInt32(values[axis]);
        }
    }

    if (result == UART_OK)
    {
        result = UART_WriteString(")");
    }
    return result;
}
#endif

static UART_Status_t UART_WriteTelemetry(void)
{
    UART_Status_t result;
#if TEST_ICM
    uint8_t icm_available = (uint8_t)((g_icm_initialized != 0U) &&
                                      (g_icm_status == ICM_OK));
#endif
#if TEST_BMP
    uint8_t bmp_available = (uint8_t)((g_bmp_initialized != 0U) &&
                                      (g_bmp_status == BMP_OK));
#endif

    result = UART_WriteUInt32(Board_GetTick());
    if (result != UART_OK)
    {
        return result;
    }

#if TEST_ICM
    result = UART_WriteString(" | ");
    if (result == UART_OK)
    {
        result = UART_WriteComponentStatus("ICM", g_icm_initialized,
                                           g_icm_status);
    }
    if ((result == UART_OK) && (g_icm_status == ICM_ERR_ID))
    {
        result = UART_WriteString(" WHO_AM_I=0x");
        if (result == UART_OK)
        {
            static const char hex_digits[] = "0123456789ABCDEF";
            uint8_t device_id = ICM_GetWhoAmI();

            result = UART_WriteChar(hex_digits[device_id >> 4]);
            if (result == UART_OK)
            {
                result = UART_WriteChar(hex_digits[device_id & 0x0FU]);
            }
        }
        if (result == UART_OK)
        {
            result = UART_WriteString(" expected=0x12");
        }
    }
    if ((result == UART_OK) && (icm_available != 0U))
    {
        result = UART_WriteFloatVector(" | Accel[g]=(",
                                       g_icm_data.accel_g);
        if (result == UART_OK)
        {
            result = UART_WriteRawVector(" raw=(", g_icm_data.accel_raw);
        }
        if (result == UART_OK)
        {
            result = UART_WriteString(" | Temp[C]=");
        }
        if (result == UART_OK)
        {
            result = UART_WriteFixed(g_icm_data.temperature_c, 2U);
        }
        if (result == UART_OK)
        {
            result = UART_WriteString(" raw=");
        }
        if (result == UART_OK)
        {
            result = UART_WriteInt32(g_icm_data.temperature_raw);
        }
        if (result == UART_OK)
        {
            result = UART_WriteFloatVector(" | Gyro[dps]=(",
                                           g_icm_data.gyro_dps);
        }
        if (result == UART_OK)
        {
            result = UART_WriteRawVector(" raw=(", g_icm_data.gyro_raw);
        }
    }
    if (result != UART_OK)
    {
        return result;
    }
#endif

#if TEST_BMP
    result = UART_WriteString(" | ");
    if (result == UART_OK)
    {
        result = UART_WriteComponentStatus("BMP", g_bmp_initialized,
                                           g_bmp_status);
    }
    if ((result == UART_OK) && (bmp_available != 0U))
    {
        result = UART_WriteString(" P=");
        if (result == UART_OK)
        {
            result = UART_WriteFixed(g_bmp_data.pressure_pa, 0U);
        }
        if (result == UART_OK)
        {
            result = UART_WriteString(" alt=");
        }
        if (result == UART_OK)
        {
            result = UART_WriteFixed(g_bmp_data.altitude_m, 1U);
        }
    }
    if (result != UART_OK)
    {
        return result;
    }
#endif

#if TEST_MOTOR
    result = UART_WriteString(" | ");
    if (result == UART_OK)
    {
        result = UART_WriteComponentStatus("M", g_motor_initialized,
                                           g_motor_status);
    }
    if (result == UART_OK)
    {
        result = UART_WriteString((g_motor_test_all != 0U) ? " ALL " : " CH");
    }
    if (g_motor_test_all != 0U)
    {
        uint8_t ch;

        for (ch = 0U; (ch < MOTOR_COUNT) && (result == UART_OK); ch++)
        {
            result = UART_WriteString(" M");
            if (result == UART_OK)
            {
                result = UART_WriteUInt32((uint32_t)ch + 1U);
            }
            if (result == UART_OK)
            {
                result = UART_WriteString("=");
            }
            if (result == UART_OK)
            {
                result = UART_WriteUInt32(
                    Motor_GetActualPulseUs((Motor_Channel_t)ch));
            }
            if (result == UART_OK)
            {
                result = UART_WriteString("/");
            }
            if (result == UART_OK)
            {
                result = UART_WriteUInt32(g_motor_target_pulse_us[ch]);
            }
        }
    }
    else if (result == UART_OK)
    {
        result = UART_WriteUInt32((uint32_t)g_motor_selected_channel + 1U);
        if (result == UART_OK)
        {
            result = UART_WriteString(" pulse_us=");
        }
        if (result == UART_OK)
        {
            result = UART_WriteUInt32(Motor_GetActualPulseUs(
                g_motor_selected_channel));
        }
        if (result == UART_OK)
        {
            result = UART_WriteString("/");
        }
        if (result == UART_OK)
        {
            result = UART_WriteUInt32(
                g_motor_target_pulse_us[g_motor_selected_channel]);
        }
    }
    if (result != UART_OK)
    {
        return result;
    }
#endif

    return UART_WriteString("\r\n");
}
#endif

void MotorBench_Run(void)
{
    if (Board_Init() == 0U)
    {
        for (;;)
        {
        }
    }

#if TEST_UART
    g_uart_status = (uint8_t)UART_Init(UART_BAUD_RATE);
    if (g_uart_status != UART_OK)
    {
        for (;;)
        {
        }
    }
#endif

#if TEST_ICM
    g_icm_status = (uint8_t)ICM_Init();
    g_icm_initialized = (uint8_t)(g_icm_status == ICM_OK);
#endif

#if TEST_BMP
    g_bmp_status = (uint8_t)BMP_Init();
    g_bmp_initialized = (uint8_t)(g_bmp_status == BMP_OK);
#endif

#if TEST_MOTOR
    g_motor_status = (uint8_t)Motor_Init();
    g_motor_initialized = (uint8_t)(g_motor_status == MOTOR_OK);
    if (g_motor_initialized != 0U)
    {
        g_motor_status = (uint8_t)Motor_Arm();
        if (g_motor_status == MOTOR_OK)
        {
            Motor_EmergencyStopAll();
        }
        else
        {
            g_motor_initialized = 0U;
        }
    }
#endif

#if TEST_UART
    Board_DelayMs(100U);
    g_uart_status = (uint8_t)UART_WriteString(
        "UAV UART READY | USART1 115200 8-N-1\r\n");
    if (g_uart_status == UART_OK)
    {
        g_uart_status = (uint8_t)UART_WriteTelemetryHeader();
    }
#endif

    for (;;)
    {
        uint32_t current_tick = Board_GetTick();
#if TEST_ICM
        static uint32_t last_icm_tick;
#endif
#if TEST_BMP
        static uint32_t last_bmp_tick;
#endif
#if TEST_UART
        static uint32_t last_telemetry_tick;
        char command;
#endif

#if TEST_ICM
        if ((g_icm_initialized != 0U) &&
            ((uint32_t)(current_tick - last_icm_tick) >= BENCH_ICM_INTERVAL_MS))
        {
            last_icm_tick = current_tick;
            g_icm_status = (uint8_t)ICM_Read(&g_icm_data);
        }
#endif

#if TEST_BMP
        if ((g_bmp_initialized != 0U) &&
            ((uint32_t)(current_tick - last_bmp_tick) >= BENCH_BMP_INTERVAL_MS))
        {
            BMP_Status_t bmp_res;
            last_bmp_tick = current_tick;
            bmp_res = BMP_Read(&g_bmp_data);
            if (bmp_res != BMP_ERR_DATA)
            {
                g_bmp_status = (uint8_t)bmp_res;
            }
        }
#endif

#if TEST_UART
        do
        {
            g_uart_status = (uint8_t)UART_TryReadChar(&command);
            if (g_uart_status == UART_OK)
            {
#if TEST_MOTOR
                UART_ProcessMotorCommand(command);
#endif
            }
        }
        while (g_uart_status == UART_OK);

        if (g_uart_status == UART_ERR_NO_DATA)
        {
            g_uart_status = UART_OK;
        }

        if ((uint32_t)(current_tick - last_telemetry_tick) >=
            BENCH_TELEMETRY_INTERVAL_MS)
        {
            last_telemetry_tick = current_tick;
            g_uart_status = (uint8_t)UART_WriteTelemetry();
        }
#endif

#if TEST_MOTOR
        if (g_motor_initialized != 0U)
        {
            g_motor_status = (uint8_t)Motor_Update();
        }
#endif
    }
}

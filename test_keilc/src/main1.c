#include <stdint.h>

#include "board.h"
#include "bmp.h"
#include "icm.h"
#include "motor.h"
#include "motor_Cfg.h"
#include "uart.h"
#include "uart_Cfg.h"

/* Enable one component at a time when performing bench tests. */
#define TEST_ICM   1
#define TEST_BMP   1
#define TEST_MOTOR 1
#define TEST_UART  1

/* Keep the propellers removed during all motor/ESC bench tests. */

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
#endif

#if TEST_UART
volatile uint8_t g_uart_status = UART_ERR_NOT_INITIALIZED;
#endif

#if TEST_UART
static UART_Status_t UART_WriteSensorStatus(uint8_t enabled,
                                            uint8_t initialized,
                                            uint8_t status)
{
    UART_Status_t result;

    if (enabled == 0U)
    {
        return UART_WriteString("OFF");
    }
    if (initialized == 0U)
    {
        result = UART_WriteString("INIT_ERR_");
    }
    else if (status == 0U)
    {
        result = UART_WriteString("OK");
    }
    else
    {
        result = UART_WriteString("ERR_");
    }

    if ((result == UART_OK) && (status != 0U))
    {
        result = UART_WriteUInt32(status);
    }

    return result;
}

#if TEST_ICM || TEST_BMP
static UART_Status_t UART_WriteFixedField(uint8_t available,
                                          float value,
                                          uint8_t decimal_places)
{
    UART_Status_t result = UART_WriteChar(',');

    if ((result == UART_OK) && (available != 0U))
    {
        result = UART_WriteFixed(value, decimal_places);
    }
    else if (result == UART_OK)
    {
        result = UART_WriteString("NA");
    }

    return result;
}
#endif

static UART_Status_t UART_WriteTelemetryHeader(void)
{
    UART_Status_t result;

    result = UART_WriteString("ms");
    if (result != UART_OK) {
        return result;
    }
#if TEST_ICM
    result = UART_WriteString(",icm_status,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,icm_temp_c");
    if (result != UART_OK) {
        return result;
    }
#endif
#if TEST_BMP
    result = UART_WriteString(",bmp_status,pressure_pa,bmp_temp_c,altitude_m");
    if (result != UART_OK) {
        return result;
    }
#endif
#if TEST_MOTOR
    result = UART_WriteString(",motor_status,current_raw,current_mv");
    if (result != UART_OK) {
        return result;
    }
#endif
    return UART_WriteString("\r\n");
}
static UART_Status_t UART_WriteTelemetry(void)
{
    UART_Status_t result;
#if TEST_ICM
    uint8_t icm_available = 0U;
#endif
#if TEST_BMP
    uint8_t bmp_available = 0U;
#endif
#if TEST_MOTOR
    uint8_t motor_available = 0U;
    uint16_t current_raw = 0U;
#endif

#if TEST_ICM
    icm_available = (uint8_t)((g_icm_initialized != 0U) &&
                              (g_icm_status == ICM_OK));
#endif
#if TEST_BMP
    bmp_available = (uint8_t)((g_bmp_initialized != 0U) &&
                              (g_bmp_status == BMP_OK));
#endif
#if TEST_MOTOR
    if (g_motor_initialized != 0U)
    {
        g_motor_status = (uint8_t)Motor_ReadCurrentRaw(&current_raw);
        motor_available = (uint8_t)(g_motor_status == MOTOR_OK);
    }
#endif

    result = UART_WriteUInt32(Board_GetTick());
    if (result != UART_OK)
    {
        return result;
    }
    result = UART_WriteChar(',');
    if (result != UART_OK)
    {
        return result;
    }
    result = UART_WriteSensorStatus(
        TEST_ICM,
#if TEST_ICM
        g_icm_initialized,
        g_icm_status
#else
        0U,
        0U
#endif
    );
    if (result != UART_OK)
    {
        return result;
    }

#if TEST_ICM
    result = UART_WriteFixedField(icm_available,
                                  g_icm_data.accel_g[0], 3U);
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(icm_available,
                                      g_icm_data.accel_g[1], 3U);
    }
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(icm_available,
                                      g_icm_data.accel_g[2], 3U);
    }
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(icm_available,
                                      g_icm_data.gyro_dps[0], 2U);
    }
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(icm_available,
                                      g_icm_data.gyro_dps[1], 2U);
    }
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(icm_available,
                                      g_icm_data.gyro_dps[2], 2U);
    }
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(icm_available,
                                      g_icm_data.temperature_c, 2U);
    }
#else
    result = UART_WriteString(",NA,NA,NA,NA,NA,NA,NA");
#endif
    if (result != UART_OK)
    {
        return result;
    }

    result = UART_WriteChar(',');
    if (result != UART_OK)
    {
        return result;
    }
    result = UART_WriteSensorStatus(
        TEST_BMP,
#if TEST_BMP
        g_bmp_initialized,
        g_bmp_status
#else
        0U,
        0U
#endif
    );
    if (result != UART_OK)
    {
        return result;
    }

#if TEST_BMP
    result = UART_WriteFixedField(bmp_available,
                                  g_bmp_data.pressure_pa, 1U);
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(bmp_available,
                                      g_bmp_data.temperature_c, 2U);
    }
    if (result == UART_OK)
    {
        result = UART_WriteFixedField(bmp_available,
                                      g_bmp_data.altitude_m, 2U);
    }
#else
    result = UART_WriteString(",NA,NA,NA");
#endif
    if (result != UART_OK)
    {
        return result;
    }

    result = UART_WriteChar(',');
    if (result != UART_OK)
    {
        return result;
    }

#if TEST_MOTOR
    if (g_motor_initialized == 0U)
    {
        result = UART_WriteString("INIT_ERR_");
    }
    else if (g_motor_status == MOTOR_OK)
    {
        result = UART_WriteString("OK");
    }
    else
    {
        result = UART_WriteString("ERR_");
    }
    if ((result == UART_OK) && (g_motor_status != MOTOR_OK))
    {
        result = UART_WriteUInt32(g_motor_status);
    }
    if (result == UART_OK)
    {
        result = UART_WriteChar(',');
    }
    if ((result == UART_OK) && (motor_available != 0U))
    {
        result = UART_WriteUInt32(current_raw);
    }
    else if (result == UART_OK)
    {
        result = UART_WriteString("NA");
    }
    if (result == UART_OK)
    {
        result = UART_WriteChar(',');
    }
    if ((result == UART_OK) && (motor_available != 0U))
    {
        result = UART_WriteUInt32(
            ((uint32_t)current_raw * MOTOR_ADC_REFERENCE_MV) /
            MOTOR_CURRENT_ADC_MAX);
    }
    else if (result == UART_OK)
    {
        result = UART_WriteString("NA");
    }
#else
    result = UART_WriteString("OFF,NA,NA");
#endif
    if (result != UART_OK)
    {
        return result;
    }

    return UART_WriteString("\r\n");
}
#endif

int main(void)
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
    Board_DelayMs(100U);
    g_uart_status = (uint8_t)UART_WriteString("UAV UART READY\r\n");
    if (g_uart_status == UART_OK)
    {
        g_uart_status = (uint8_t)UART_WriteTelemetryHeader();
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
        g_motor_status = (uint8_t)Motor_SetAllPulseUs(
            MOTOR_PWM_STOP_PULSE_US);
    }
#endif

    for (;;)
    {
#if TEST_UART
        static uint32_t last_telemetry_tick;
        uint32_t current_tick = Board_GetTick();
#endif

#if TEST_ICM
        if (g_icm_initialized != 0U)
        {
            g_icm_status = (uint8_t)ICM_Read(&g_icm_data);
        }
#endif

#if TEST_BMP
        if (g_bmp_initialized != 0U)
        {
            g_bmp_status = (uint8_t)BMP_Read(&g_bmp_data);
        }
#endif

#if TEST_UART
        if ((uint32_t)(current_tick - last_telemetry_tick) >=
            UART_TELEMETRY_INTERVAL_MS)
        {
            last_telemetry_tick = current_tick;
            g_uart_status = (uint8_t)UART_WriteTelemetry();
        }
#endif

        Board_DelayMs(10U);
    }
}

#include "flight.h"

#include <math.h>

#include "ahrs.h"
#include "ahrs_Cfg.h"
#include "attitude_preview.h"
#include "bmp.h"
#include "board.h"
#include "flight_Cfg.h"
#include "icm.h"
#include "motor.h"
#include "nrf24.h"
#include "vertical_preview.h"

/* BMP388 is not a touchdown detector. This target deliberately never arms
 * TIM2 outputs or writes a non-stop pulse, even with a valid radio command. */
volatile FlightMonitor_t flight_monitor;

static RadioLink_t rx_link;
static VerticalPreview_t trajectory;
static AttitudePreview_t attitude_control;
static AHRS_t attitude;
static AltEstimator_t altitude;
static PT1_Filter_t gyro_lpf[3];
static float gyro_filtered[3];
static float accel_body[3];
static float ground_pressure_pa;
static uint32_t imu_sample_us;
static uint32_t baro_sample_ms;
static uint8_t gyro_ok;
static uint8_t attitude_ready;
static uint8_t radio_ok;
static uint8_t drain_radio = 1U;

static uint8_t Flight_AccelNearGravity(void)
{
    float sq = accel_body[0] * accel_body[0] + accel_body[1] * accel_body[1] +
               accel_body[2] * accel_body[2];

    return (uint8_t)((sq > AHRS_ACC_MIN_G * AHRS_ACC_MIN_G) &&
                     (sq < AHRS_ACC_MAX_G * AHRS_ACC_MAX_G));
}

static uint8_t Flight_ImuFresh(uint32_t now_us)
{
    return (uint8_t)((attitude_ready != 0U) &&
        ((uint32_t)(now_us - imu_sample_us) < FLIGHT_IMU_TIMEOUT_US));
}

static uint8_t Flight_HeightFresh(uint32_t now_ms)
{
    return (uint8_t)((altitude.initialized != 0U) &&
        ((uint32_t)(now_ms - baro_sample_ms) < FLIGHT_BMP_STALE_MS));
}

static uint8_t Flight_CanStart(uint32_t now_ms)
{
    return (uint8_t)(Flight_ImuFresh(Board_GetMicros()) && Flight_HeightFresh(now_ms) &&
        Flight_AccelNearGravity() &&
        (fabsf(attitude.roll_deg) <= FLIGHT_START_MAX_TILT_DEG) &&
        (fabsf(attitude.pitch_deg) <= FLIGHT_START_MAX_TILT_DEG));
}

static void Flight_StopPreview(void)
{
    uint8_t i;

    AttitudePreview_Reset(&attitude_control);
    for (i = 0U; i < MOTOR_COUNT; i++)
    {
        flight_monitor.preview_us[i] = MOTOR_PWM_STOP_PULSE_US;
    }
}

static void Flight_SampleGroundPressure(void)
{
    BMP_Data_t data;
    uint32_t start = Board_GetTick();
    uint8_t count = 0U;
    float pressure_sum = 0.0f;

    while ((count < 20U) && ((uint32_t)(Board_GetTick() - start) < 1500U))
    {
        if (BMP_Read(&data) == BMP_OK)
        {
            pressure_sum += data.pressure_pa;
            count++;
        }
        Board_DelayMs(5U);
    }
    if ((count == 20U) && (pressure_sum > 0.0f))
    {
        ground_pressure_pa = pressure_sum / 20.0f;
    }
}

static void Flight_PollImu(void)
{
    ICM_Data_t sample;
    ICM_Status_t status;
    float gyro_body[3];
    uint16_t preview[MOTOR_COUNT];
    uint32_t now_us;
    float dt;
    uint8_t i;

    if (gyro_ok == 0U)
    {
        return;
    }
    status = ICM_ReadFresh(&sample);
    now_us = Board_GetMicros();
    if ((attitude_ready != 0U) && !Flight_ImuFresh(now_us))
    {
        attitude_ready = 0U;
        Alt_Init(&altitude);
        VerticalPreview_Update(&trajectory, 0.0f, 0U, 0U);
        Flight_StopPreview();
    }
    if (status != ICM_OK)
    {
        return;
    }

    AHRS_MapToBody(sample.accel_g, accel_body);
    AHRS_MapToBody(sample.gyro_dps, gyro_body);
    if (attitude_ready == 0U)
    {
        if (Flight_AccelNearGravity() != 0U)
        {
            AHRS_Reset(&attitude, accel_body);
            for (i = 0U; i < 3U; i++)
            {
                PT1_Reset(&gyro_lpf[i], gyro_body[i]);
            }
            imu_sample_us = now_us;
            attitude_ready = 1U;
        }
        return;
    }

    dt = (float)(uint32_t)(now_us - imu_sample_us) * 1.0e-6f;
    imu_sample_us = now_us;
    for (i = 0U; i < 3U; i++)
    {
        gyro_filtered[i] = PT1_Apply(&gyro_lpf[i], gyro_body[i], dt);
    }
    AHRS_Update(&attitude, gyro_body, accel_body, dt);
    if (Flight_HeightFresh(Board_GetTick()) != 0U)
    {
        Alt_Predict(&altitude, AHRS_GetVerticalAccel(&attitude, accel_body), dt);
    }
    if ((trajectory.phase != PREVIEW_IDLE) && (trajectory.phase != PREVIEW_FAULT))
    {
        if (!AttitudePreview_Update(&attitude_control, &attitude, gyro_filtered, dt, preview))
        {
            VerticalPreview_Update(&trajectory, 0.0f, 0U, 0U);
            Flight_StopPreview();
            return;
        }
        for (i = 0U; i < MOTOR_COUNT; i++)
        {
            flight_monitor.preview_us[i] = preview[i];
        }
    }
}

static void Flight_PollBaro(uint32_t now_ms)
{
    BMP_Data_t data;

    if ((altitude.initialized != 0U) && !Flight_HeightFresh(now_ms))
    {
        /* A recovering sample must not conceal a timeout that already happened. */
        Alt_Init(&altitude);
        VerticalPreview_Update(&trajectory, 0.0f, 0U, 0U);
        Flight_StopPreview();
    }
    if ((ground_pressure_pa > 0.0f) && Flight_ImuFresh(Board_GetMicros()) &&
        (BMP_Read(&data) == BMP_OK))
    {
        Alt_Correct(&altitude, BMP_PressureToAltitude(data.pressure_pa, ground_pressure_pa),
                    (float)(uint32_t)(now_ms - baro_sample_ms) * 1.0e-3f);
        baro_sample_ms = now_ms;
    }
}

static void Flight_PollRadio(uint32_t now_ms)
{
    uint8_t frame[RADIO_FRAME_BYTES];
    Nrf24RxResult_t result;
    RadioEvent_t event;

    if (RadioLink_Expire(&rx_link, now_ms) != 0U)
    {
        VerticalPreview_Land(&trajectory);
        drain_radio = 1U;
    }
    if (radio_ok == 0U)
    {
        return;
    }
    result = Nrf24_Receive(frame);     /* at most one packet per poll; no ACK wait */
    if (result == NRF24_EMPTY)
    {
        drain_radio = 0U;
        return;
    }
    if (result == NRF24_IO_ERROR)
    {
        RadioLink_Init(&rx_link);
        drain_radio = 1U;
        VerticalPreview_Land(&trajectory);
        return;
    }
    if (drain_radio != 0U)
    {
        return;      /* discard startup/expired FIFO traffic until FIFO is empty */
    }
    event = RadioLink_Receive(&rx_link, frame, now_ms);
    if (event == RADIO_EVENT_PRESS)
    {
        VerticalPreview_Press(&trajectory, Flight_CanStart(now_ms));
    }
    else if (event == RADIO_EVENT_SAFE)
    {
        VerticalPreview_Land(&trajectory);
    }
}

static void Flight_UpdatePreview(uint32_t now_ms, float dt)
{
    uint8_t imu_ok = Flight_ImuFresh(Board_GetMicros());
    uint8_t height_ok = (uint8_t)(imu_ok && Flight_HeightFresh(now_ms));
    uint32_t led_slot = now_ms % 1400U;
    VerticalPhase_t previous = trajectory.phase;

    /* No trustworthy ground detector is installed. Never synthesize touchdown
     * from a pressure reading, a timer, or the virtual reference reaching 0. */
    VerticalPreview_Update(&trajectory, dt, height_ok, 0U);
    if ((trajectory.phase != previous) &&
        ((trajectory.phase == PREVIEW_IDLE) || (trajectory.phase == PREVIEW_FAULT)))
    {
        Flight_StopPreview();
    }
    flight_monitor.phase = (uint8_t)trajectory.phase;
    flight_monitor.link_ok = rx_link.linked;
    flight_monitor.imu_ok = imu_ok;
    flight_monitor.height_ok = height_ok;
    flight_monitor.roll_deg = attitude.roll_deg;
    flight_monitor.pitch_deg = attitude.pitch_deg;
    flight_monitor.height_m = height_ok ? altitude.altitude_m : 0.0f;
    flight_monitor.height_reference_m = trajectory.target_m;

    if ((radio_ok == 0U) || (height_ok == 0U) || (trajectory.phase == PREVIEW_FAULT))
    {
        Board_StatusLedSet((uint8_t)((now_ms / 85U) & 1U));
    }
    else if ((rx_link.linked == 0U) && (trajectory.phase == PREVIEW_IDLE))
    {
        Board_StatusLedSet(0U);
    }
    else
    {
        Board_StatusLedSet((uint8_t)((led_slot < (uint32_t)(trajectory.phase + 1) * 160U) &&
                                    ((led_slot % 160U) < 65U)));
    }
}

void Flight_Run(void)
{
    ICM_CalResult_t cal;
    uint32_t last_imu;
    uint32_t last_bmp;
    uint32_t last_radio;
    uint32_t last_preview;
    uint8_t i;

    if (Board_Init() == 0U)
    {
        for (;;) {}
    }
    Board_StatusLedInit();
    if (Motor_Init() != MOTOR_OK)
    {
        for (;;)
        {
            Board_StatusLedSet((uint8_t)((Board_GetTick() / 85U) & 1U));
        }
    }
    Motor_Disarm();
    AttitudePreview_Init(&attitude_control);
    Flight_StopPreview();
    Alt_Init(&altitude);
    RadioLink_Init(&rx_link);
    for (i = 0U; i < 3U; i++)
    {
        PT1_Init(&gyro_lpf[i], FLIGHT_GYRO_LPF_HZ);
    }
    gyro_ok = (uint8_t)((ICM_Init() == ICM_OK) && ICM_IsKnownId() &&
                        (ICM_CalibrateGyro(1000U, &cal) == ICM_OK));
    if (BMP_Init() == BMP_OK)
    {
        Flight_SampleGroundPressure();
    }
    radio_ok = Nrf24_Init(NRF24_RX);
    last_imu = Board_GetMicros();
    last_bmp = Board_GetTick();
    last_radio = last_preview = last_bmp;

    for (;;)
    {
        uint32_t now_us = Board_GetMicros();
        uint32_t now_ms;

        if ((uint32_t)(now_us - last_imu) >= FLIGHT_IMU_POLL_US)
        {
            last_imu = now_us;
            Flight_PollImu();
        }
        now_ms = Board_GetTick();
        if ((uint32_t)(now_ms - last_radio) >= FLIGHT_RADIO_POLL_MS)
        {
            last_radio = now_ms;
            Flight_PollRadio(now_ms);
        }
        if ((uint32_t)(now_ms - last_bmp) >= FLIGHT_BMP_POLL_MS)
        {
            last_bmp = now_ms;
            Flight_PollBaro(now_ms);
        }
        if ((uint32_t)(now_ms - last_preview) >= FLIGHT_PREVIEW_STEP_MS)
        {
            Flight_UpdatePreview(now_ms, (float)(uint32_t)(now_ms - last_preview) * 1.0e-3f);
            last_preview = now_ms;
        }
    }
}

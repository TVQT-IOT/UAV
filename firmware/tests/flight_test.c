/* Real receiver, safety logic and mixer with a host clock and fake sensors/radio.
 * No mock for Motor_TryArm or Motor_WriteAllImmediate: using one fails to link. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../src/app/flight.c"

static uint32_t clock_us;
static uint8_t pending[RADIO_FRAME_BYTES];
static Nrf24RxResult_t next_rx;
static ICM_Status_t sample_status;
static BMP_Status_t pressure_status;

uint8_t Board_Init(void) { return 1U; }
void Board_StatusLedInit(void) {}
void Board_StatusLedSet(uint8_t on) { (void)on; }
uint32_t Board_GetMicros(void) { return clock_us; }
uint32_t Board_GetTick(void) { return clock_us / 1000U; }
void Board_DelayMs(uint32_t delta) { clock_us += delta * 1000U; }
Motor_Status_t Motor_Init(void) { return MOTOR_OK; }
void Motor_Disarm(void) {}
ICM_Status_t ICM_Init(void) { return ICM_OK; }
uint8_t ICM_IsKnownId(void) { return 1U; }
ICM_Status_t ICM_CalibrateGyro(uint16_t count, ICM_CalResult_t *result)
{ (void)count; (void)result; return ICM_OK; }
ICM_Status_t ICM_ReadFresh(ICM_Data_t *data)
{
    if (sample_status == ICM_OK)
    {
        memset(data, 0, sizeof(*data));
        data->accel_g[AHRS_BODY_Z_SRC] = -AHRS_BODY_Z_SIGN;
    }
    return sample_status;
}
BMP_Status_t BMP_Init(void) { return BMP_OK; }
BMP_Status_t BMP_Read(BMP_Data_t *data)
{ data->pressure_pa = 100000.0f; return pressure_status; }
float BMP_PressureToAltitude(float pressure, float ref)
{ assert(pressure == ref); return 0.0f; }
uint8_t Nrf24_Init(Nrf24Mode_t mode) { assert(mode == NRF24_RX); return 1U; }
Nrf24RxResult_t Nrf24_Receive(uint8_t frame[RADIO_FRAME_BYTES])
{
    Nrf24RxResult_t result = next_rx;

    if (result == NRF24_FRAME) memcpy(frame, pending, sizeof(pending));
    next_rx = NRF24_EMPTY;
    return result;
}

static void Reset(void)
{
    unsigned axis;

    clock_us = 100000U;
    gyro_ok = radio_ok = 1U;
    attitude_ready = 0U;
    drain_radio = 1U;
    trajectory.phase = PREVIEW_IDLE;
    trajectory.target_m = 0.0f;
    ground_pressure_pa = 100000.0f;
    sample_status = ICM_OK;
    pressure_status = BMP_OK;
    next_rx = NRF24_EMPTY;
    RadioLink_Init(&rx_link);
    Alt_Init(&altitude);
    AttitudePreview_Init(&attitude_control);
    Flight_StopPreview();
    for (axis = 0U; axis < 3U; axis++) PT1_Init(&gyro_lpf[axis], FLIGHT_GYRO_LPF_HZ);
    Flight_PollImu();
    Flight_PollBaro(Board_GetTick());
    assert(Flight_CanStart(Board_GetTick()));
}

static void Frame(uint32_t seq, RadioButtonLevel_t level)
{
    Radio_FrameEncode(pending, seq, level);
    next_rx = NRF24_FRAME;
    Flight_PollRadio(Board_GetTick());
}

enum { STEP_NO_RADIO, STEP_CHECK_LOSS, STEP_KEEP_HELD };

static void Step(unsigned steps, unsigned radio_mode)
{
    unsigned i;

    for (i = 0U; i < steps; i++)
    {
        clock_us += 10000U;
        Flight_PollImu();
        Flight_PollBaro(Board_GetTick());
        if ((radio_mode == STEP_KEEP_HELD) && ((i % 4U) == 0U))
            Frame(rx_link.last_seq + 1U, RADIO_BUTTON_DOWN);
        else if (radio_mode == STEP_CHECK_LOSS)
            Flight_PollRadio(Board_GetTick());
        Flight_UpdatePreview(Board_GetTick(), 0.01f);
    }
}

static void TestButtonAndFrame(void)
{
    RadioButton_t button;
    RadioLink_t link;
    uint8_t frame[RADIO_FRAME_BYTES];

    RadioButton_Init(&button, 1U, UINT32_MAX - 15U);
    assert(RadioButton_Update(&button, 1U, 100U) == RADIO_BUTTON_SAFE);
    assert(RadioButton_Update(&button, 0U, 101U) == RADIO_BUTTON_SAFE);
    assert(RadioButton_Update(&button, 1U, 110U) == RADIO_BUTTON_SAFE);
    assert(RadioButton_Update(&button, 0U, 113U) == RADIO_BUTTON_SAFE);
    assert(RadioButton_Update(&button, 0U, 143U) == RADIO_BUTTON_RELEASED);
    assert(RadioButton_Update(&button, 1U, 144U) == RADIO_BUTTON_RELEASED);
    assert(RadioButton_Update(&button, 1U, 174U) == RADIO_BUTTON_RELEASED);
    assert(RadioButton_Update(&button, 1U, 223U) == RADIO_BUTTON_DOWN);
    assert(RadioButton_Update(&button, 0U, 240U) == RADIO_BUTTON_DOWN);
    assert(RadioButton_Update(&button, 0U, 270U) == RADIO_BUTTON_DOWN);
    assert(RadioButton_Update(&button, 0U, 343U) == RADIO_BUTTON_RELEASED);

    RadioLink_Init(&link);
    Radio_FrameEncode(frame, UINT32_MAX, RADIO_BUTTON_RELEASED);
    assert(RadioLink_Receive(&link, frame, 1U) == RADIO_EVENT_NONE);
    Radio_FrameEncode(frame, 0U, RADIO_BUTTON_DOWN);
    assert(RadioLink_Receive(&link, frame, 2U) == RADIO_EVENT_PRESS);
    assert(RadioLink_Receive(&link, frame, 3U) == RADIO_EVENT_NONE);
    Radio_FrameEncode(frame, UINT32_MAX, RADIO_BUTTON_RELEASED);
    assert(RadioLink_Receive(&link, frame, 4U) == RADIO_EVENT_NONE);
    Radio_FrameEncode(frame, 1U, RADIO_BUTTON_RELEASED);
    frame[2] = 99U;
    assert(RadioLink_Receive(&link, frame, 5U) == RADIO_EVENT_NONE);
    assert(link.last_rx_ms == 2U);
    assert(!RadioLink_Expire(&link, 2U + RADIO_LOST_MS - 1U));
    assert(RadioLink_Expire(&link, 2U + RADIO_LOST_MS));
}

static void TestNormalSequence(void)
{
    float before;

    Reset();
    Frame(1U, RADIO_BUTTON_RELEASED);  /* queued before first empty FIFO */
    assert(!rx_link.linked);
    Flight_PollRadio(Board_GetTick());
    Frame(2U, RADIO_BUTTON_DOWN);     /* a button held when receiver comes up */
    assert(trajectory.phase == PREVIEW_IDLE);
    Frame(3U, RADIO_BUTTON_RELEASED);
    Frame(4U, RADIO_BUTTON_DOWN);
    Step(10U, STEP_KEEP_HELD);
    assert(trajectory.phase == PREVIEW_CLIMB && trajectory.target_m > 0.0f);
    Step(340U, STEP_KEEP_HELD);      /* holding must not switch to descent */
    assert(trajectory.phase == PREVIEW_HOLD && trajectory.target_m == FLIGHT_PREVIEW_HEIGHT_M);
    Frame(rx_link.last_seq + 1U, RADIO_BUTTON_RELEASED);
    Frame(rx_link.last_seq + 1U, RADIO_BUTTON_DOWN);
    assert(trajectory.phase == PREVIEW_DESCEND);
    before = trajectory.target_m;
    Step(1U, STEP_KEEP_HELD);
    assert(trajectory.phase == PREVIEW_DESCEND && trajectory.target_m < before);
    Step(600U, STEP_KEEP_HELD);
    assert(trajectory.phase == PREVIEW_WAIT_GROUND && trajectory.target_m == 0.0f);
    assert(altitude.altitude_m == 0.0f);  /* BMP zero is not touchdown */
    Frame(rx_link.last_seq + 1U, RADIO_BUTTON_RELEASED);
    Frame(rx_link.last_seq + 1U, RADIO_BUTTON_DOWN);
    assert(trajectory.phase == PREVIEW_WAIT_GROUND);
    VerticalPreview_Update(&trajectory, 0.01f, 1U, 1U); /* test-only ground confirmation */
    assert(trajectory.phase == PREVIEW_IDLE);
}

static void TestLossAndSensors(void)
{
    unsigned i;

    Reset();
    Flight_PollRadio(Board_GetTick());
    Frame(30U, RADIO_BUTTON_RELEASED);
    Frame(31U, RADIO_BUTTON_DOWN);
    Step(20U, 1U);
    assert(trajectory.phase == PREVIEW_CLIMB);
    Step(10U, 1U);
    assert(!rx_link.linked && trajectory.phase == PREVIEW_DESCEND);
    /* Next boot's held button and new press cannot interrupt descent. */
    Frame(0U, RADIO_BUTTON_DOWN);
    Frame(1U, RADIO_BUTTON_RELEASED);
    Frame(2U, RADIO_BUTTON_DOWN);
    assert(trajectory.phase == PREVIEW_DESCEND);
    sample_status = ICM_ERR_NO_DATA;
    Step(3U, 1U);
    assert(trajectory.phase == PREVIEW_FAULT && !flight_monitor.height_ok);
    for (i = 0U; i < MOTOR_COUNT; i++)
    {
        assert(flight_monitor.preview_us[i] == MOTOR_PWM_STOP_PULSE_US);
    }

    Reset();
    Flight_PollRadio(Board_GetTick());
    Frame(10U, RADIO_BUTTON_RELEASED);
    Frame(11U, RADIO_BUTTON_DOWN);
    Step(8U, 0U);
    Frame(12U, RADIO_BUTTON_SAFE);
    assert(trajectory.phase == PREVIEW_DESCEND);

    Reset();
    pressure_status = BMP_ERR_DATA;
    Step(FLIGHT_BMP_STALE_MS / 10U + 1U, 1U);
    Frame(1U, RADIO_BUTTON_RELEASED);
    Frame(2U, RADIO_BUTTON_DOWN);
    assert(trajectory.phase == PREVIEW_IDLE && !flight_monitor.height_ok);

    Reset();
    Flight_PollRadio(Board_GetTick());
    Frame(1U, RADIO_BUTTON_RELEASED);
    Frame(2U, RADIO_BUTTON_DOWN);
    assert(trajectory.phase == PREVIEW_CLIMB);
    /* Baro recovers on the first poll after timeout, before the next state tick. */
    for (i = 0U; i < FLIGHT_BMP_STALE_MS / 10U; i++)
    {
        clock_us += 10000U;
        Flight_PollImu();
    }
    Flight_PollBaro(Board_GetTick());
    assert(Flight_HeightFresh(Board_GetTick()));
    assert(trajectory.phase == PREVIEW_FAULT);
}

static void TestAttitude(void)
{
    AttitudePreview_t control;
    AHRS_t a = {0};
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    float c[3] = {-100.0f, -100.0f, 0.0f};
    float m[MOTOR_COUNT];
    uint16_t outputs[MOTOR_COUNT];
    float scale;

    AttitudePreview_Init(&control);
    a.roll_deg = 5.0f;
    assert(AttitudePreview_Update(&control, &a, gyro, 0.002f, outputs));
    assert(outputs[0] > outputs[1] && outputs[2] > outputs[3]);
    AttitudePreview_Reset(&control);
    a.roll_deg = 0.0f;
    a.pitch_deg = 5.0f;
    assert(AttitudePreview_Update(&control, &a, gyro, 0.002f, outputs));
    assert(outputs[2] > outputs[0] && outputs[3] > outputs[1]);
    scale = AttitudePreview_Mix(120.0f, c, m);
    assert(scale > 0.0f && scale < 1.0f);
    assert(fabsf((m[0] + m[1] + m[2] + m[3]) * 0.25f - 120.0f) < 0.001f);
    assert(fabsf((m[0] - m[1] - m[2] + m[3]) * 0.25f) < 0.001f); /* no unwanted yaw */
}

int main(void)
{
    TestButtonAndFrame();
    TestNormalSequence();
    TestLossAndSensors();
    TestAttitude();
    puts("Radio button, flight preview, loss handling, and attitude tests passed");
    return 0;
}

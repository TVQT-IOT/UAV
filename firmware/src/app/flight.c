#include "flight.h"

#include <math.h>
#include <stdlib.h>

#include "ahrs.h"
#include "bmp.h"
#include "board.h"
#include "flight_Cfg.h"
#include "icm.h"
#include "motor.h"
#include "motor_Cfg.h"
#include "pid.h"
#include "sensor_probe.h"
#include "uart.h"
#include "uart_Cfg.h"

/*
 * APP_MODE_FLIGHT - bo dieu khien can bang qua UART (Hercules / Raspberry Pi)
 *
 *   A        : ARM (ga = 0, goc nghieng < 20 deg, cam bien OK)
 *   space/0/K: DISARM ngay lap tuc (cat motor)
 *   + / -    : tang / giam ga 1%      m : ga = 0
 *   w / s    : pitch dat -/+ 2 deg (w = chui mui ve truoc)
 *   a / d    : roll dat -/+ 2 deg     q / e : yaw rate -/+ 15 dps
 *   x        : dua tat ca goc dat ve 0
 *   T        : bat/tat DRY-RUN (khi DISARM: tinh mixer nhung KHONG quay motor)
 *   c / l / z: hieu chuan gyro / accel phang / dat do cao 0
 *   #RP kp ki kd   #Y kp ki kd   #A kp   #?   : chinh PID qua UART
 *   h        : tro giup              . : heartbeat (khong lam gi)
 */

#define FLIGHT_LOOP_PERIOD_US   (1000000UL / FLIGHT_LOOP_HZ)
#define FLIGHT_LINE_MAX         48U

typedef struct
{
    uint8_t armed;
    uint8_t dry_run;
    int16_t throttle;              /* 0..1000 */
    float roll_sp_deg;
    float pitch_sp_deg;
    float yaw_rate_sp_dps;
    float rate_sp[3];
    float pid_out[3];
    float motor_units[MOTOR_COUNT];
    uint16_t motor_pulse[MOTOR_COUNT];
    uint8_t imu_errors;
    uint32_t crash_start_ms;
    uint32_t zero_throttle_start_ms;
    uint32_t last_rx_ms;
    uint32_t loop_time_us;
    uint32_t loop_time_max_us;
    uint8_t sensors_ok;
} Flight_State_t;

static Flight_State_t fl;
static AHRS_t fl_ahrs;
static AltEstimator_t fl_alt;
static PID_t fl_pid_roll;
static PID_t fl_pid_pitch;
static PID_t fl_pid_yaw;
static float fl_angle_kp = FLIGHT_ANGLE_KP;
static PT1_Filter_t fl_gyro_lpf[3];
static ICM_Data_t fl_icm;
static float fl_gyro_body[3];
static float fl_gyro_filtered[3];
static float fl_accel_body[3];
static uint8_t fl_bmp_ok;
static float fl_ground_pressure_pa;
static char fl_line[FLIGHT_LINE_MAX];
static uint8_t fl_line_length;
static uint8_t fl_line_active;

/* Mixer: M1 front-right, M2 front-left, M3 rear-right, M4 rear-left.
 * Roll right (+) -> left motors up; pitch up (+) -> front motors up;
 * yaw right (+) -> CCW motors up (their reaction torque turns the frame CW). */
static const float fl_mix_roll[MOTOR_COUNT]  = {-1.0f, 1.0f, -1.0f, 1.0f};
static const float fl_mix_pitch[MOTOR_COUNT] = { 1.0f, 1.0f, -1.0f, -1.0f};
static const float fl_mix_yaw[MOTOR_COUNT]   =
{
    (float)(-(FLIGHT_M1_DIR)), (float)(-(FLIGHT_M2_DIR)),
    (float)(-(FLIGHT_M3_DIR)), (float)(-(FLIGHT_M4_DIR))
};

#if FLIGHT_USE_START_OFFSETS
static const uint16_t fl_start_pulse[MOTOR_COUNT] =
{
    MOTOR_BENCH_M1_START_PULSE_US,
    MOTOR_BENCH_M2_START_PULSE_US,
    MOTOR_BENCH_M3_START_PULSE_US,
    MOTOR_BENCH_M4_START_PULSE_US
};
#endif

/* -------------------------------------------------------------------------- */

static float Flight_Clamp(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

static uint16_t Flight_UnitsToPulse(uint8_t channel, float units)
{
    units = Flight_Clamp(units, 0.0f, 1000.0f);
#if FLIGHT_USE_START_OFFSETS
    return (uint16_t)((float)fl_start_pulse[channel] +
                      units * (float)(MOTOR_PWM_MAX_PULSE_US -
                                      fl_start_pulse[channel]) / 1000.0f);
#else
    (void)channel;
    return (uint16_t)(MOTOR_PWM_MIN_PULSE_US + units);
#endif
}

static void Flight_ResetPids(void)
{
    PID_Reset(&fl_pid_roll);
    PID_Reset(&fl_pid_pitch);
    PID_Reset(&fl_pid_yaw);
}

static void Flight_StopMotors(void)
{
    uint8_t channel;

    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        fl.motor_pulse[channel] = MOTOR_PWM_STOP_PULSE_US;
    }
    (void)Motor_WriteAllImmediate(fl.motor_pulse);
}

static void Flight_Disarm(const char *reason)
{
    uint8_t was_armed = fl.armed;

    fl.armed = 0U;
    fl.throttle = 0;
    Flight_StopMotors();
    Flight_ResetPids();
    if (was_armed != 0U)
    {
        UART_Printf("\r\n*** DISARM: %s ***\r\n", reason);
    }
}

static void Flight_TryArm(void)
{
    uint32_t now = Board_GetTick();

    if (fl.armed != 0U)
    {
        return;
    }
    if (fl.sensors_ok == 0U)
    {
        UART_WriteString("ARM bi tu choi: ICM loi.\r\n");
        return;
    }
    if (fl.throttle != 0)
    {
        UART_WriteString("ARM bi tu choi: dua ga ve 0 truoc (lenh m).\r\n");
        return;
    }
    if ((fabsf(fl_ahrs.roll_deg) > FLIGHT_ARM_MAX_TILT_DEG) ||
        (fabsf(fl_ahrs.pitch_deg) > FLIGHT_ARM_MAX_TILT_DEG))
    {
        UART_WriteString("ARM bi tu choi: UAV dang nghieng qua nhieu.\r\n");
        return;
    }

    fl.dry_run = 0U;
    fl.roll_sp_deg = 0.0f;
    fl.pitch_sp_deg = 0.0f;
    fl.yaw_rate_sp_dps = 0.0f;
    fl.crash_start_ms = 0U;
    fl.zero_throttle_start_ms = now;
    fl.last_rx_ms = now;
    Flight_ResetPids();
    fl.armed = 1U;
    UART_WriteString("\r\n*** ARMED - motor quay idle. Space/0 = cat khan cap ***\r\n");
}

static void Flight_PrintGains(void)
{
    UART_Printf("PID: A kp=%.2f | RP kp=%.3f ki=%.3f kd=%.4f | "
                "Y kp=%.3f ki=%.3f kd=%.4f\r\n",
                fl_angle_kp,
                fl_pid_roll.kp, fl_pid_roll.ki, fl_pid_roll.kd,
                fl_pid_yaw.kp, fl_pid_yaw.ki, fl_pid_yaw.kd);
}

static void Flight_PrintHelp(void)
{
    UART_WriteString("\r\n--------------- FLIGHT (THAO CANH khi thu lan dau) ---------------\r\n"
        " A : ARM            space / 0 / K : DISARM (cat motor ngay)\r\n"
        " + - : ga +/-1%     m : ga = 0\r\n"
        " w s : pitch dat    a d : roll dat    q e : yaw rate    x : ve 0\r\n"
        " T : DRY-RUN (DISARM, xem mixer phan ung khi nghieng tay)\r\n"
        " c : calib gyro     l : calib accel phang     z : do cao = 0\r\n"
        " #RP kp ki kd | #Y kp ki kd | #A kp | #?  (Enter de gui)\r\n"
        " h : tro giup\r\n"
        "------------------------------------------------------------------\r\n");
    Flight_PrintGains();
}

/* "#RP 0.5 1.5 0.008", "#Y 1 1.5 0", "#A 4", "#?" */
static void Flight_ParseLine(const char *line)
{
    char key[3] = {0, 0, 0};
    float values[3];
    uint8_t count = 0U;
    uint8_t index = 0U;
    const char *cursor = line;
    char *end;

    while ((*cursor == ' ') && (*cursor != '\0'))
    {
        cursor++;
    }
    while ((index < 2U) && (((*cursor >= 'A') && (*cursor <= 'Z')) ||
                            ((*cursor >= 'a') && (*cursor <= 'z')) ||
                            (*cursor == '?')))
    {
        key[index] = (char)((*cursor >= 'a') ? (*cursor - 32) : *cursor);
        index++;
        cursor++;
    }
    while (count < 3U)
    {
        double value = strtod(cursor, &end);

        if (end == cursor)
        {
            break;
        }
        values[count] = (float)value;
        count++;
        cursor = end;
    }

    if ((key[0] == 'R') && (key[1] == 'P') && (count == 3U))
    {
        PID_SetGains(&fl_pid_roll, values[0], values[1], values[2]);
        PID_SetGains(&fl_pid_pitch, values[0], values[1], values[2]);
    }
    else if ((key[0] == 'Y') && (count == 3U))
    {
        PID_SetGains(&fl_pid_yaw, values[0], values[1], values[2]);
    }
    else if ((key[0] == 'A') && (count >= 1U))
    {
        fl_angle_kp = values[0];
    }
    else if (key[0] != '?')
    {
        UART_WriteString("Lenh PID sai. Vi du: #RP 0.5 1.5 0.008\r\n");
        return;
    }
    Flight_PrintGains();
}

static void Flight_CalibrateGyro(void)
{
    ICM_CalResult_t result;
    ICM_Status_t status;

    do
    {
        UART_WriteString("Hieu chuan gyro... GIU YEN UAV\r\n");
        UART_Flush();
        status = ICM_CalibrateGyro(1000U, &result);
        UART_Printf("  bias[dps] %+.3f %+.3f %+.3f -> %s\r\n",
                    result.mean[0], result.mean[1], result.mean[2],
                    ICM_StatusString(status));
        if (status == ICM_ERR_MOTION)
        {
            Board_DelayMs(500U);
        }
    }
    while (status == ICM_ERR_MOTION);

    if ((status == ICM_OK) && (ICM_Read(&fl_icm) == ICM_OK))
    {
        AHRS_MapToBody(fl_icm.accel_g, fl_accel_body);
        AHRS_Reset(&fl_ahrs, fl_accel_body);
    }
}

static void Flight_SetGroundReference(void)
{
    BMP_Data_t data;
    float sum = 0.0f;
    uint8_t count = 0U;
    uint32_t start = Board_GetTick();

    if (fl_bmp_ok == 0U)
    {
        return;
    }
    while ((count < 20U) && ((uint32_t)(Board_GetTick() - start) < 1500U))
    {
        if (BMP_Read(&data) == BMP_OK)
        {
            sum += data.pressure_pa;
            count++;
        }
        Board_DelayMs(5U);
    }
    if (count > 0U)
    {
        fl_ground_pressure_pa = sum / (float)count;
        Alt_Init(&fl_alt);
    }
}

static void Flight_HandleChar(char command)
{
    fl.last_rx_ms = Board_GetTick();

    if (fl_line_active != 0U)
    {
        if ((command == '\r') || (command == '\n'))
        {
            fl_line[fl_line_length] = '\0';
            fl_line_active = 0U;
            Flight_ParseLine(fl_line);
        }
        else if (fl_line_length < (FLIGHT_LINE_MAX - 1U))
        {
            fl_line[fl_line_length] = command;
            fl_line_length++;
        }
        return;
    }

    switch (command)
    {
        case ' ': case '0': case 'K': case 'k':
            fl.dry_run = 0U;
            Flight_Disarm("lenh cat motor");
            break;
        case 'A':
            Flight_TryArm();
            break;
        case '+': case '=':
            if (fl.armed != 0U)
            {
                fl.throttle = (int16_t)Flight_Clamp(
                    (float)(fl.throttle + FLIGHT_THROTTLE_STEP),
                    0.0f, (float)FLIGHT_THROTTLE_MAX);
            }
            break;
        case '-': case '_':
            fl.throttle = (int16_t)Flight_Clamp(
                (float)(fl.throttle - FLIGHT_THROTTLE_STEP),
                0.0f, (float)FLIGHT_THROTTLE_MAX);
            break;
        case 'm': case 'M':
            fl.throttle = 0;
            break;
        case 'w':
            fl.pitch_sp_deg = Flight_Clamp(fl.pitch_sp_deg - FLIGHT_ANGLE_STEP_DEG,
                                           -FLIGHT_MAX_ANGLE_DEG,
                                           FLIGHT_MAX_ANGLE_DEG);
            break;
        case 's':
            fl.pitch_sp_deg = Flight_Clamp(fl.pitch_sp_deg + FLIGHT_ANGLE_STEP_DEG,
                                           -FLIGHT_MAX_ANGLE_DEG,
                                           FLIGHT_MAX_ANGLE_DEG);
            break;
        case 'a':
            fl.roll_sp_deg = Flight_Clamp(fl.roll_sp_deg - FLIGHT_ANGLE_STEP_DEG,
                                          -FLIGHT_MAX_ANGLE_DEG,
                                          FLIGHT_MAX_ANGLE_DEG);
            break;
        case 'd':
            fl.roll_sp_deg = Flight_Clamp(fl.roll_sp_deg + FLIGHT_ANGLE_STEP_DEG,
                                          -FLIGHT_MAX_ANGLE_DEG,
                                          FLIGHT_MAX_ANGLE_DEG);
            break;
        case 'q':
            fl.yaw_rate_sp_dps = Flight_Clamp(
                fl.yaw_rate_sp_dps - FLIGHT_YAW_RATE_STEP_DPS,
                -FLIGHT_MAX_YAW_RATE_DPS, FLIGHT_MAX_YAW_RATE_DPS);
            break;
        case 'e':
            fl.yaw_rate_sp_dps = Flight_Clamp(
                fl.yaw_rate_sp_dps + FLIGHT_YAW_RATE_STEP_DPS,
                -FLIGHT_MAX_YAW_RATE_DPS, FLIGHT_MAX_YAW_RATE_DPS);
            break;
        case 'x': case 'X':
            fl.roll_sp_deg = 0.0f;
            fl.pitch_sp_deg = 0.0f;
            fl.yaw_rate_sp_dps = 0.0f;
            break;
        case 'T':
            if (fl.armed == 0U)
            {
                fl.dry_run = (uint8_t)!fl.dry_run;
                Flight_ResetPids();
                UART_Printf("DRY-RUN %s (motor KHONG quay)\r\n",
                            (fl.dry_run != 0U) ? "BAT" : "TAT");
            }
            break;
        case 'c':
            if (fl.armed == 0U)
            {
                Flight_CalibrateGyro();
            }
            break;
        case 'l':
            if (fl.armed == 0U)
            {
                ICM_CalResult_t result;
                ICM_Status_t status = ICM_CalibrateAccelLevel(500U, &result);

                UART_Printf("Calib accel: %s (bias %+.4f %+.4f %+.4f g)\r\n",
                            ICM_StatusString(status),
                            result.bias[0], result.bias[1], result.bias[2]);
            }
            break;
        case 'z':
            if (fl.armed == 0U)
            {
                Flight_SetGroundReference();
                UART_WriteString("Do cao = 0 m\r\n");
            }
            break;
        case '#':
            fl_line_active = 1U;
            fl_line_length = 0U;
            break;
        case 'h': case 'H': case '?':
            Flight_PrintHelp();
            break;
        default:
            break;      /* '.', CR, LF: heartbeat only */
    }
}

static void Flight_SafetyChecks(uint32_t now_ms)
{
    if (fl.armed == 0U)
    {
        return;
    }

    if (fl.imu_errors >= FLIGHT_IMU_ERROR_LIMIT)
    {
        Flight_Disarm("loi doc ICM");
        return;
    }

    if ((fabsf(fl_ahrs.roll_deg) > FLIGHT_CRASH_ANGLE_DEG) ||
        (fabsf(fl_ahrs.pitch_deg) > FLIGHT_CRASH_ANGLE_DEG))
    {
        if (fl.crash_start_ms == 0U)
        {
            fl.crash_start_ms = (now_ms == 0U) ? 1U : now_ms;
        }
        else if ((uint32_t)(now_ms - fl.crash_start_ms) > FLIGHT_CRASH_TIME_MS)
        {
            Flight_Disarm("goc nghieng qua lon (lat/rot)");
            return;
        }
    }
    else
    {
        fl.crash_start_ms = 0U;
    }

    if (fl.throttle > 0)
    {
        fl.zero_throttle_start_ms = now_ms;
    }
    else if ((uint32_t)(now_ms - fl.zero_throttle_start_ms) >
             FLIGHT_AUTO_DISARM_MS)
    {
        Flight_Disarm("ga = 0 qua lau");
        return;
    }

#if (FLIGHT_LINK_TIMEOUT_MS > 0U)
    if ((uint32_t)(now_ms - fl.last_rx_ms) > FLIGHT_LINK_TIMEOUT_MS)
    {
        Flight_Disarm("mat lien lac UART");
    }
#endif
}

static void Flight_Control(float dt)
{
    float base;
    float max_units;
    uint8_t pid_active;
    uint8_t channel;

    /* Outer loop: angle -> rate setpoint. */
    fl.rate_sp[0] = Flight_Clamp(fl_angle_kp * (fl.roll_sp_deg - fl_ahrs.roll_deg),
                                 -FLIGHT_MAX_RATE_DPS, FLIGHT_MAX_RATE_DPS);
    fl.rate_sp[1] = Flight_Clamp(fl_angle_kp * (fl.pitch_sp_deg - fl_ahrs.pitch_deg),
                                 -FLIGHT_MAX_RATE_DPS, FLIGHT_MAX_RATE_DPS);
    fl.rate_sp[2] = fl.yaw_rate_sp_dps;

    if (fl.armed != 0U)
    {
        base = (fl.throttle < FLIGHT_IDLE_THROTTLE) ?
            (float)FLIGHT_IDLE_THROTTLE : (float)fl.throttle;
        pid_active = (uint8_t)(fl.throttle >= FLIGHT_PID_MIN_THROTTLE);
    }
    else if (fl.dry_run != 0U)
    {
        base = (float)FLIGHT_DRYRUN_THROTTLE;
        pid_active = 1U;
    }
    else
    {
        base = 0.0f;
        pid_active = 0U;
    }

    /* Inner loop: rate PID on filtered gyro (body FRD). */
    if (pid_active != 0U)
    {
        fl.pid_out[0] = PID_Update(&fl_pid_roll, fl.rate_sp[0],
                                   fl_gyro_filtered[0], dt, 1U);
        fl.pid_out[1] = PID_Update(&fl_pid_pitch, fl.rate_sp[1],
                                   fl_gyro_filtered[1], dt, 1U);
        fl.pid_out[2] = PID_Update(&fl_pid_yaw, fl.rate_sp[2],
                                   fl_gyro_filtered[2], dt, 1U);
    }
    else
    {
        Flight_ResetPids();
        fl.pid_out[0] = 0.0f;
        fl.pid_out[1] = 0.0f;
        fl.pid_out[2] = 0.0f;
    }

    /* Mixer + desaturation (keep attitude authority near full throttle). */
    max_units = 0.0f;
    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        fl.motor_units[channel] = base +
            fl.pid_out[0] * fl_mix_roll[channel] +
            fl.pid_out[1] * fl_mix_pitch[channel] +
            fl.pid_out[2] * fl_mix_yaw[channel];
        if (fl.motor_units[channel] > max_units)
        {
            max_units = fl.motor_units[channel];
        }
    }
    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        if (max_units > 1000.0f)
        {
            fl.motor_units[channel] -= (max_units - 1000.0f);
        }
        fl.motor_units[channel] = Flight_Clamp(fl.motor_units[channel],
                                               (float)FLIGHT_IDLE_THROTTLE,
                                               1000.0f);
    }

    if (fl.armed != 0U)
    {
        for (channel = 0U; channel < MOTOR_COUNT; channel++)
        {
            fl.motor_pulse[channel] =
                Flight_UnitsToPulse(channel, fl.motor_units[channel]);
        }
        if (Motor_WriteAllImmediate(fl.motor_pulse) != MOTOR_OK)
        {
            Flight_Disarm("loi ghi PWM");
        }
    }
    else
    {
        Flight_StopMotors();
    }
}

static void Flight_Telemetry(void)
{
    uint8_t channel;
    uint16_t preview[MOTOR_COUNT];

    for (channel = 0U; channel < MOTOR_COUNT; channel++)
    {
        preview[channel] = ((fl.armed != 0U) || (fl.dry_run == 0U)) ?
            fl.motor_pulse[channel] :
            Flight_UnitsToPulse(channel, fl.motor_units[channel]);
    }

    UART_Printf("%s thr=%3d | R=%+6.1f/%+5.1f P=%+6.1f/%+5.1f "
                "Yr=%+6.1f/%+5.1f | pid %+4.0f %+4.0f %+4.0f | ",
                (fl.armed != 0U) ? "ARM" : ((fl.dry_run != 0U) ? "DRY" : "OFF"),
                (int)fl.throttle,
                fl_ahrs.roll_deg, fl.roll_sp_deg,
                fl_ahrs.pitch_deg, fl.pitch_sp_deg,
                fl_gyro_filtered[2], fl.yaw_rate_sp_dps,
                fl.pid_out[0], fl.pid_out[1], fl.pid_out[2]);
    UART_Printf("M %4u %4u %4u %4u | h=%+.2f | loop %lu/%lu us\r\n",
                (unsigned)preview[0], (unsigned)preview[1],
                (unsigned)preview[2], (unsigned)preview[3],
                fl_alt.altitude_m,
                (unsigned long)fl.loop_time_us,
                (unsigned long)fl.loop_time_max_us);
    fl.loop_time_max_us = 0U;
}

void Flight_Run(void)
{
    ICM_Status_t icm_status;
    uint32_t last_loop_us;
    uint32_t last_bmp_ms;
    uint32_t last_baro_sample_ms;
    uint32_t last_telemetry_ms;
    uint8_t axis;
    char command;

    if (Board_Init() == 0U)
    {
        for (;;)
        {
        }
    }
    (void)UART_Init(UART_BAUD_RATE);
    Board_DelayMs(100U);
    UART_WriteString("\r\n\r\n=== UAV FLIGHT CONTROLLER (Mahony + PID) ===\r\n"
                     "!!! THAO CANH QUAT khi thu lan dau / chinh PID !!!\r\n");

    fl.armed = 0U;
    fl.dry_run = 0U;
    if (Motor_Init() != MOTOR_OK)
    {
        UART_WriteString("Motor_Init loi - dung.\r\n");
        for (;;)
        {
        }
    }
    Flight_StopMotors();

    {
        SensorProbe_Result_t probe;

        SensorProbe_Run(&probe, 0U);     /* pick SPI mode / BMP bus */
    }
    icm_status = ICM_Init();
    fl.sensors_ok = (uint8_t)((icm_status == ICM_OK) &&
                              (ICM_IsKnownId() != 0U));
    if ((icm_status == ICM_OK) && (ICM_IsKnownId() == 0U))
    {
        UART_WriteString("ICM: WHO_AM_I la -> KHONG cho ARM. "
                         "Kiem tra bang SENSOR_TEST.\r\n");
    }
    UART_Printf("ICM-20602: %s (WHO_AM_I 0x%02X), %.0f Hz, +/-%.0f dps, "
                "+/-%.0f g\r\n",
                ICM_StatusString(icm_status), ICM_GetWhoAmI(),
                ICM_GetSampleRateHz(), ICM_GetGyroRangeDps(),
                ICM_GetAccelRangeG());
    fl_bmp_ok = (uint8_t)(BMP_Init() == BMP_OK);
    UART_Printf("BMP388   : %s\r\n", fl_bmp_ok ? "OK" : "loi (bo qua do cao)");

    PID_Init(&fl_pid_roll, FLIGHT_RATE_RP_KP, FLIGHT_RATE_RP_KI,
             FLIGHT_RATE_RP_KD, FLIGHT_RATE_RP_I_LIMIT,
             FLIGHT_RATE_RP_OUT_LIMIT, FLIGHT_D_LPF_HZ);
    PID_Init(&fl_pid_pitch, FLIGHT_RATE_RP_KP, FLIGHT_RATE_RP_KI,
             FLIGHT_RATE_RP_KD, FLIGHT_RATE_RP_I_LIMIT,
             FLIGHT_RATE_RP_OUT_LIMIT, FLIGHT_D_LPF_HZ);
    PID_Init(&fl_pid_yaw, FLIGHT_RATE_Y_KP, FLIGHT_RATE_Y_KI,
             FLIGHT_RATE_Y_KD, FLIGHT_RATE_Y_I_LIMIT,
             FLIGHT_RATE_Y_OUT_LIMIT, FLIGHT_D_LPF_HZ);
    for (axis = 0U; axis < 3U; axis++)
    {
        PT1_Init(&fl_gyro_lpf[axis], FLIGHT_GYRO_LPF_HZ);
    }
    Alt_Init(&fl_alt);

    UART_WriteString("ESC arming (1000 us trong 2 s)...\r\n");
    (void)Motor_Arm();

    if (fl.sensors_ok != 0U)
    {
        Flight_CalibrateGyro();
    }
    else
    {
        UART_WriteString("ICM LOI -> KHONG THE ARM. Chay che do SENSOR_TEST "
                         "de kiem tra day.\r\n");
    }
    Flight_SetGroundReference();
    Flight_PrintHelp();

    last_loop_us = Board_GetMicros();
    last_bmp_ms = Board_GetTick();
    last_baro_sample_ms = last_bmp_ms;
    last_telemetry_ms = last_bmp_ms;
    fl.last_rx_ms = last_bmp_ms;

    for (;;)
    {
        uint32_t now_us = Board_GetMicros();
        uint32_t now_ms = Board_GetTick();

        if ((uint32_t)(now_us - last_loop_us) >= FLIGHT_LOOP_PERIOD_US)
        {
            float dt = (float)(now_us - last_loop_us) * 1.0e-6f;
            uint32_t start_us = now_us;

            last_loop_us = now_us;
            dt = Flight_Clamp(dt, 0.0005f, 0.01f);

            if ((fl.sensors_ok != 0U) && (ICM_Read(&fl_icm) == ICM_OK))
            {
                fl.imu_errors = 0U;
                AHRS_MapToBody(fl_icm.accel_g, fl_accel_body);
                AHRS_MapToBody(fl_icm.gyro_dps, fl_gyro_body);
                for (axis = 0U; axis < 3U; axis++)
                {
                    fl_gyro_filtered[axis] =
                        PT1_Apply(&fl_gyro_lpf[axis], fl_gyro_body[axis], dt);
                }
                AHRS_Update(&fl_ahrs, fl_gyro_body, fl_accel_body, dt);
                Alt_Predict(&fl_alt,
                            AHRS_GetVerticalAccel(&fl_ahrs, fl_accel_body), dt);
            }
            else if (fl.imu_errors < 255U)
            {
                fl.imu_errors++;
            }

            Flight_SafetyChecks(now_ms);
            Flight_Control(dt);

            fl.loop_time_us = Board_GetMicros() - start_us;
            if (fl.loop_time_us > fl.loop_time_max_us)
            {
                fl.loop_time_max_us = fl.loop_time_us;
            }
        }

        if ((fl_bmp_ok != 0U) &&
            ((uint32_t)(now_ms - last_bmp_ms) >= FLIGHT_BMP_POLL_MS))
        {
            BMP_Data_t data;

            last_bmp_ms = now_ms;
            if (BMP_Read(&data) == BMP_OK)
            {
                Alt_Correct(&fl_alt,
                            BMP_PressureToAltitude(data.pressure_pa,
                                                   fl_ground_pressure_pa),
                            (float)(now_ms - last_baro_sample_ms) * 1.0e-3f);
                last_baro_sample_ms = now_ms;
            }
        }

        while (UART_TryReadChar(&command) == UART_OK)
        {
            Flight_HandleChar(command);
        }

        if ((uint32_t)(now_ms - last_telemetry_ms) >= FLIGHT_TELEMETRY_MS)
        {
            last_telemetry_ms = now_ms;
            if (UART_GetTxFree() > 300U)
            {
                Flight_Telemetry();
            }
        }
    }
}

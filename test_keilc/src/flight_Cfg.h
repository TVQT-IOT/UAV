#ifndef FLIGHT_CFG_H
#define FLIGHT_CFG_H

/* ======================= Vong dieu khien ================================ */
#define FLIGHT_LOOP_HZ              500U     /* = toc do ICM (icm_Cfg.h)   */
#define FLIGHT_TELEMETRY_MS         100U
#define FLIGHT_BMP_POLL_MS          10U
#define FLIGHT_GYRO_LPF_HZ          80.0f    /* PT1 them sau DLPF 92 Hz    */

/* ======================= Bo tri motor (Quad X) ========================== */
/*
 * Theo DOCS.md: M1 = truoc-phai, M2 = truoc-trai, M3 = sau-phai, M4 = sau-trai
 * (PA0..PA3 -> SIG1..SIG4 cua ESC). Chieu quay nhin TU TREN XUONG:
 * mac dinh kieu "props in": truoc-phai & sau-trai quay NGUOC kim dong ho,
 * truoc-trai & sau-phai quay CUNG kim dong ho. Sua neu khung cua ban khac.
 */
#define FLIGHT_MOTOR_CW             (1)
#define FLIGHT_MOTOR_CCW            (-1)
#define FLIGHT_M1_DIR               FLIGHT_MOTOR_CCW
#define FLIGHT_M2_DIR               FLIGHT_MOTOR_CW
#define FLIGHT_M3_DIR               FLIGHT_MOTOR_CW
#define FLIGHT_M4_DIR               FLIGHT_MOTOR_CCW

/* ======================= Ga (don vi 0..1000) ============================ */
#define FLIGHT_THROTTLE_STEP        10
#define FLIGHT_THROTTLE_MAX         800      /* chua 20% cho PID           */
#define FLIGHT_IDLE_THROTTLE        30       /* motor quay cham khi ARM    */
#define FLIGHT_PID_MIN_THROTTLE     120      /* PID chi chay khi ga >= muc */
#define FLIGHT_DRYRUN_THROTTLE      300      /* ga gia lap o che do 'T'    */
/*
 * 1 = anh xa 0..1000 len [MOTOR_BENCH_Mx_START_PULSE_US .. 2000 us] cho tung
 *     motor (bu nguong khoi dong khac nhau do bench da do, vd M4 = 1343 us).
 * 0 = 1000 + ga (dung khi ESC da duoc calib dai ga dong deu).
 */
#define FLIGHT_USE_START_OFFSETS    1

/* ======================= PID (bat dau, CAN TINH CHINH) ================== */
/* Vong goc (P): toc do dat [dps] = KP * sai so goc [deg] */
#define FLIGHT_ANGLE_KP             4.0f
#define FLIGHT_MAX_ANGLE_DEG        25.0f
#define FLIGHT_MAX_RATE_DPS         200.0f

/* Vong toc do Roll/Pitch: dau ra don vi ga (~us) */
#define FLIGHT_RATE_RP_KP           0.50f
#define FLIGHT_RATE_RP_KI           1.50f
#define FLIGHT_RATE_RP_KD           0.008f
#define FLIGHT_RATE_RP_I_LIMIT      100.0f
#define FLIGHT_RATE_RP_OUT_LIMIT    300.0f

/* Vong toc do Yaw */
#define FLIGHT_RATE_Y_KP            1.00f
#define FLIGHT_RATE_Y_KI            1.50f
#define FLIGHT_RATE_Y_KD            0.0f
#define FLIGHT_RATE_Y_I_LIMIT       100.0f
#define FLIGHT_RATE_Y_OUT_LIMIT     200.0f

#define FLIGHT_D_LPF_HZ             40.0f

/* Lenh tu UART */
#define FLIGHT_ANGLE_STEP_DEG       2.0f
#define FLIGHT_YAW_RATE_STEP_DPS    15.0f
#define FLIGHT_MAX_YAW_RATE_DPS     120.0f

/* ======================= An toan ======================================== */
#define FLIGHT_ARM_MAX_TILT_DEG     20.0f    /* chi cho ARM khi gan phang  */
#define FLIGHT_CRASH_ANGLE_DEG      60.0f    /* nghieng qua -> DISARM      */
#define FLIGHT_CRASH_TIME_MS        300U
#define FLIGHT_IMU_ERROR_LIMIT      10U      /* loi doc lien tiep -> DISARM */
#define FLIGHT_AUTO_DISARM_MS       15000U   /* ga = 0 qua lau -> DISARM   */
/*
 * Mat lien lac UART: neu > 0, khi ARM ma khong nhan ky tu nao trong khoang
 * nay se DISARM. Bat (vd 1000) khi Raspberry Pi gui lenh / heartbeat '.'.
 */
#define FLIGHT_LINK_TIMEOUT_MS      0U

#endif

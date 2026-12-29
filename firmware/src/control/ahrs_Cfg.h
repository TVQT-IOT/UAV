#ifndef AHRS_CFG_H
#define AHRS_CFG_H

/*
 * Khung than UAV (body frame) dung trong toan bo firmware: FRD
 *   X = mui (Forward), Y = phai (Right), Z = xuong (Down).
 *   Roll  > 0 : nghieng canh PHAI xuong
 *   Pitch > 0 : ngoc MUI len
 *   Yaw   > 0 : quay mui sang PHAI (cung chieu kim dong ho nhin tu tren)
 *
 * Anh xa truc cam bien ICM -> truc than:  body[i] = SIGN * sensor[SRC]
 * Mac dinh: chip ICM nam ngang, mat chip huong LEN, mui ten X cua chip
 * huong ve MUI may bay (=> chip Y huong sang trai, chip Z huong len).
 *
 * Kiem tra bang lenh 'f' trong che do SENSOR_TEST:
 *   - Dat phang: Roll ~ 0, Pitch ~ 0
 *   - Ngoc mui len: Pitch DUONG ; nghieng canh phai xuong: Roll DUONG
 * Neu sai chieu, sua SRC/SIGN ben duoi (phai giu la phep quay hop le,
 * tuc doi dau 2 truc hoac hoan vi 2 truc kem doi dau 1 truc).
 */
#define AHRS_BODY_X_SRC   0
#define AHRS_BODY_X_SIGN  (1.0f)
#define AHRS_BODY_Y_SRC   1
#define AHRS_BODY_Y_SIGN  (-1.0f)
#define AHRS_BODY_Z_SRC   2
#define AHRS_BODY_Z_SIGN  (-1.0f)

/* Mahony filter gains. */
#define AHRS_KP                0.8f    /* accel correction (1/s)        */
#define AHRS_KI                0.02f   /* gyro bias learning            */
#define AHRS_KP_STARTUP        10.0f   /* fast convergence after reset  */
#define AHRS_STARTUP_TIME_S    1.5f
/* Use accel correction only when |a| is near 1 g (rejects vibration
 * and manoeuvre acceleration). */
#define AHRS_ACC_MIN_G         0.85f
#define AHRS_ACC_MAX_G         1.15f

/* Altitude complementary filter (baro + vertical acceleration). */
#define ALT_FILTER_OMEGA       1.5f    /* rad/s, lower = trust accel more */
#define ALT_BARO_LPF_HZ        4.0f

#endif

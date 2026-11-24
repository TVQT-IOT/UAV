#ifndef ICM_CFG_H
#define ICM_CFG_H

#define ICM_REG_SMPLRT_DIV     0x19U
#define ICM_REG_CONFIG         0x1AU
#define ICM_REG_GYRO_CONFIG    0x1BU
#define ICM_REG_ACCEL_CONFIG   0x1CU
#define ICM_REG_ACCEL_CONFIG2  0x1DU
#define ICM_REG_FIFO_EN        0x23U
#define ICM_REG_ACCEL_XOUT_H   0x3BU
#define ICM_REG_USER_CTRL      0x6AU
#define ICM_REG_PWR_MGMT_1     0x6BU
#define ICM_REG_PWR_MGMT_2     0x6CU
#define ICM_REG_WHO_AM_I       0x75U
#define ICM_REG_I2C_IF         0x70U

#define ICM_WHO_AM_I_VALUE      0x12U
#define ICM_OUTPUT_DATA_BYTES   14U
#define ICM_ACCEL_COUNTS_PER_G  16384.0f
#define ICM_GYRO_COUNTS_PER_DPS 131.0f

#endif

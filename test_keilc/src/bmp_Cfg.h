#ifndef BMP_CFG_H
#define BMP_CFG_H

#define BMP_REG_CHIP_ID       0x00U
#define BMP_REG_ERR           0x02U
#define BMP_REG_DATA          0x04U
#define BMP_REG_STATUS        0x03U
#define BMP_REG_CALIB_DATA    0x31U
#define BMP_REG_PWR_CTRL      0x1BU
#define BMP_REG_OSR           0x1CU
#define BMP_REG_ODR           0x1DU
#define BMP_REG_CONFIG        0x1FU
#define BMP_REG_CMD           0x7EU

#define BMP_CHIP_ID_VALUE     0x50U
#define BMP_CALIB_DATA_BYTES  21U
#define BMP_DATA_BYTES        6U

#define BMP_DEFAULT_SEA_LEVEL_PRESSURE_PA 101325.0f

#endif

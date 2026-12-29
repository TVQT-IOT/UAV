#ifndef BMP_CFG_H
#define BMP_CFG_H

/* ---------------- BMP388 register map (datasheet BST-BMP388-DS001) ------ */
#define BMP_REG_CHIP_ID       0x00U
#define BMP_REG_ERR           0x02U
#define BMP_REG_STATUS        0x03U
#define BMP_REG_DATA          0x04U
#define BMP_REG_SENSORTIME    0x0CU
#define BMP_REG_EVENT         0x10U
#define BMP_REG_INT_STATUS    0x11U
#define BMP_REG_FIFO_LENGTH   0x12U
#define BMP_REG_FIFO_DATA     0x14U
#define BMP_REG_FIFO_WTM      0x15U
#define BMP_REG_FIFO_CONFIG_1 0x17U
#define BMP_REG_FIFO_CONFIG_2 0x18U
#define BMP_REG_INT_CTRL      0x19U
#define BMP_REG_IF_CONF       0x1AU
#define BMP_REG_PWR_CTRL      0x1BU
#define BMP_REG_OSR           0x1CU
#define BMP_REG_ODR           0x1DU
#define BMP_REG_CONFIG        0x1FU
#define BMP_REG_CALIB_DATA    0x31U
#define BMP_REG_CMD           0x7EU

#define BMP_CHIP_ID_VALUE     0x50U   /* BMP388 */
#define BMP390_CHIP_ID_VALUE  0x60U   /* BMP390 (tuong thich thanh ghi) */
#define BMP_CALIB_DATA_BYTES  21U
#define BMP_DATA_BYTES        6U

#define BMP_CMD_SOFT_RESET    0xB6U
#define BMP_CMD_FIFO_FLUSH    0xB0U

#define BMP_STATUS_CMD_RDY    0x10U
#define BMP_STATUS_DRDY_PRESS 0x20U
#define BMP_STATUS_DRDY_TEMP  0x40U

#define BMP_ERR_FATAL         0x01U
#define BMP_ERR_CMD           0x02U
#define BMP_ERR_CONF          0x04U

#define BMP_INT_STATUS_DRDY   0x08U
/* drdy_en | int_latch | active high | push-pull */
#define BMP_INT_CTRL_DRDY     0x46U

#define BMP_FIFO_FRAME_PRESS_TEMP 0x94U
#define BMP_FIFO_FRAME_TIME       0xA0U
#define BMP_FIFO_FRAME_EMPTY      0x80U
#define BMP_FIFO_FRAME_CFG_ERR    0x44U
#define BMP_FIFO_FRAME_CFG_CHG    0x48U

#define BMP_DEFAULT_SEA_LEVEL_PRESSURE_PA 101325.0f

/* ---------------- Default configuration (used by BMP_Init) -------------- */
/* Bosch khuyen nghi cho drone: press x8, temp x1, IIR 2..3, ODR 50 Hz.     */
#define BMP_DEFAULT_OSR_P     BMP_OSR_X8
#define BMP_DEFAULT_OSR_T     BMP_OSR_X1
#define BMP_DEFAULT_ODR       BMP_ODR_50HZ
#define BMP_DEFAULT_IIR       BMP_IIR_COEF_3

#endif

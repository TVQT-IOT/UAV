#ifndef SPI_BUS_CFG_H
#define SPI_BUS_CFG_H

/*
 * Theo circuit diagram.svg: ICM-20602 va BMP388 dung chung SPI1
 *   PA5 = SCK, PA6 = MISO, PA7 = MOSI, PB12 = CS_IMU, PB0 = CS_BARO.
 * NRF_RX dung tuyen cam bien co dinh ben duoi, khong do SPI khi khoi dong.
 * nRF24L01 dung SPI2: PB13 = SCK, PB14 = MISO, PB15 = MOSI,
 * PB8 = CE va PB9 = CSN. Uu tien de ca hai cam bien tren SPI1.
 *
 * Port: SPI_BUS_PORT_SPI1 / SPI_BUS_PORT_SPI2
 * Mode: SPI_BUS_MODE_0 (CPOL=0,CPHA=0) / SPI_BUS_MODE_3 (CPOL=1,CPHA=1)
 */
#define SPI_BUS_ICM_DEFAULT_PORT  SPI_BUS_PORT_SPI1
#define SPI_BUS_ICM_DEFAULT_MODE  SPI_BUS_MODE_3
#define SPI_BUS_BMP_DEFAULT_PORT  SPI_BUS_PORT_SPI1
#define SPI_BUS_BMP_DEFAULT_MODE  SPI_BUS_MODE_3

/*
 * Toc do (tinh cho SPI1 = APB2 72 MHz; SPI2 = APB1 36 MHz tu chia it hon
 * 1 bac nen cho cung tan so):
 *   VERY_SLOW 281 kHz (chan doan), SLOW 562.5 kHz (thanh ghi cau hinh ICM
 *   <= 1 MHz), FAST 4.5 MHz (du lieu ICM/BMP <= 10 MHz).
 */
#define SPI_BUS_VERY_SLOW_PRESCALER SPI_BaudRatePrescaler_256
#define SPI_BUS_SLOW_PRESCALER      SPI_BaudRatePrescaler_128
#define SPI_BUS_FAST_PRESCALER      SPI_BaudRatePrescaler_16

#define SPI_BUS_TIMEOUT         100000UL

#endif

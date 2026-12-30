#ifndef NRF24_CFG_H
#define NRF24_CFG_H

/* Match on both builds. Use a different address for other nearby pairs.
 * This is pipe selection and error detection, not authentication. */
#define NRF24_RF_CHANNEL 76U
#define NRF24_PIPE_ADDRESS {0x59U, 0x31U, 0xC7U, 0xA2U, 0x6DU}
#define NRF24_SPI_TIMEOUT_US 200UL

#endif

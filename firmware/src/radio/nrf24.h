#ifndef NRF24_H
#define NRF24_H

#include "radio_link.h"

typedef enum
{
    NRF24_RX = 0,
    NRF24_TX
} Nrf24Mode_t;

typedef enum
{
    NRF24_IO_ERROR = 0,
    NRF24_EMPTY,
    NRF24_FRAME
} Nrf24RxResult_t;

uint8_t Nrf24_Init(Nrf24Mode_t mode);
Nrf24RxResult_t Nrf24_Receive(uint8_t frame[RADIO_FRAME_BYTES]);
/* Blocking (bounded) ACK wait: transmitter only, never in the flight loop. */
uint8_t Nrf24_Send(const uint8_t frame[RADIO_FRAME_BYTES]);

#endif

/* Actual radio driver against a mock SPI bus (no MCU, ESC or radio hardware). */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "nrf24.h"
#include "nrf24_Cfg.h"
#include "spi_bus.h"

static uint8_t registers[32][5];
static uint8_t payload[RADIO_FRAME_BYTES];
static uint8_t ok_spi = 1U;
static uint8_t ce;
static uint8_t rx_pending;
static uint8_t tx_pending;
static uint8_t sent;
static uint8_t tx_outcome;
static uint32_t clock_us;

void Board_DelayMs(uint32_t delay_ms) { clock_us += delay_ms * 1000U; }
void Board_DelayUs(uint32_t delay_us) { clock_us += delay_us; }
uint32_t Board_GetMicros(void) { return clock_us; }
void SPIBus_Init(void) {}
void SPIBus_SetRadioEnable(uint8_t enable)
{
    ce = enable;
    if ((enable != 0U) && ((registers[0][0] & 1U) == 0U) && tx_pending)
    {
        sent++;
        registers[7][0] |= tx_outcome;
        if (tx_outcome == 0x20U) tx_pending = 0U;
    }
}

uint8_t SPIBus_ExchangeTimed(SPI_BusDevice_t dev, const uint8_t *tx, uint8_t *rx,
                             uint8_t count, uint32_t timeout_us)
{
    uint8_t cmd = tx[0];
    unsigned n = count - 1U;

    assert(dev == SPI_BUS_DEVICE_NRF24 && timeout_us == NRF24_SPI_TIMEOUT_US && count > 0U);
    if (ok_spi == 0U) return 0U;
    rx[0] = (uint8_t)(registers[7][0] | (rx_pending ? 0U : 0x0EU));
    if (cmd == 0xE1U)
    {
        tx_pending = 0U;
    }
    else if (cmd == 0xE2U)
    {
        rx_pending = 0U;
    }
    else if (cmd == 0x61U)
    {
        assert(n == RADIO_FRAME_BYTES && rx_pending);
        memcpy(&rx[1], payload, n);
        rx_pending = 0U;
    }
    else if (cmd == 0xA0U)
    {
        assert(n == RADIO_FRAME_BYTES && !ce);
        memcpy(payload, &tx[1], n);
        tx_pending = 1U;
    }
    else if ((cmd & 0xE0U) == 0x20U)
    {
        if (cmd == 0x27U) registers[7][0] &= (uint8_t)~tx[1];
        else memcpy(registers[cmd & 0x1FU], &tx[1], n);
    }
    else if (cmd == 0x17U)
    {
        assert(n == 1U);
        rx[1] = rx_pending ? 0U : 1U;
    }
    else if (cmd < 0x20U)
    {
        memcpy(&rx[1], registers[cmd], n);
    }
    return 1U;
}

int main(void)
{
    uint8_t frame[RADIO_FRAME_BYTES];
    static const uint8_t message[RADIO_FRAME_BYTES] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};

    assert(Nrf24_Init(NRF24_RX) && ce);
    assert(registers[0][0] == 0x0FU && registers[0x11][0] == RADIO_FRAME_BYTES);
    assert(memcmp(registers[0x0A], registers[0x10], 5U) == 0);
    assert(Nrf24_Receive(frame) == NRF24_EMPTY);
    memcpy(payload, message, sizeof(payload));
    rx_pending = 1U;
    registers[7][0] = 0x40U;
    assert(Nrf24_Receive(frame) == NRF24_FRAME);
    assert(memcmp(frame, message, sizeof(frame)) == 0 && registers[7][0] == 0U);
    assert(Nrf24_Receive(frame) == NRF24_EMPTY && !Nrf24_Send(message));
    ok_spi = 0U;
    assert(Nrf24_Receive(frame) == NRF24_IO_ERROR);
    assert(!Nrf24_Init(NRF24_TX) && !ce);
    ok_spi = 1U;

    assert(Nrf24_Init(NRF24_TX) && !ce);
    tx_outcome = 0x20U;
    assert(Nrf24_Send(message) && sent == 1U);
    assert(memcmp(payload, message, sizeof(payload)) == 0 && !tx_pending);
    tx_outcome = 0x10U;
    assert(!Nrf24_Send(message) && sent == 2U && !tx_pending);
    tx_outcome = 0U;
    assert(!Nrf24_Send(message) && sent == 3U && !tx_pending);
    puts("nRF24 SPI, payload, ACK and TX deadline mocks passed");
    return 0;
}

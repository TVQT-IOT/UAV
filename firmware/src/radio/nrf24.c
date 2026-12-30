#include "nrf24.h"

#include "board.h"
#include "nrf24_Cfg.h"
#include "spi_bus.h"

#define NRF_R_CONFIG       0x00U
#define NRF_R_EN_AA        0x01U
#define NRF_R_EN_RXADDR    0x02U
#define NRF_R_SETUP_AW     0x03U
#define NRF_R_SETUP_RETR   0x04U
#define NRF_R_RF_CH        0x05U
#define NRF_R_RF_SETUP     0x06U
#define NRF_R_STATUS       0x07U
#define NRF_R_RX_ADDR_P0   0x0AU
#define NRF_R_TX_ADDR      0x10U
#define NRF_R_RX_PW_P0     0x11U
#define NRF_R_FIFO_STATUS  0x17U
#define NRF_R_DYNPD        0x1CU
#define NRF_R_FEATURE      0x1DU

#define NRF_W_REGISTER     0x20U
#define NRF_R_RX_PAYLOAD   0x61U
#define NRF_W_TX_PAYLOAD   0xA0U
#define NRF_FLUSH_TX       0xE1U
#define NRF_FLUSH_RX       0xE2U
#define NRF_NOP            0xFFU
#define NRF_RX_DR          0x40U
#define NRF_TX_DS          0x20U
#define NRF_MAX_RT         0x10U
#define NRF_FIFO_RX_EMPTY  0x01U
#define NRF_TX_WAIT_US     10000UL

static uint8_t nrf_ready;
static Nrf24Mode_t nrf_mode;

static uint8_t Nrf24_Command(uint8_t command, const uint8_t *out, uint8_t *in,
                              uint8_t count, uint8_t *status)
{
    uint8_t tx[1U + RADIO_FRAME_BYTES];
    uint8_t rx[1U + RADIO_FRAME_BYTES];
    uint8_t i;

    tx[0] = command;
    for (i = 0U; i < count; i++)
    {
        tx[i + 1U] = (out != 0) ? out[i] : NRF_NOP;
    }
    if ((SPIBus_ExchangeTimed(SPI_BUS_DEVICE_NRF24, tx, rx, (uint8_t)(count + 1U),
                              NRF24_SPI_TIMEOUT_US) == 0U) || ((rx[0] & 0x80U) != 0U))
    {
        return 0U;   /* bit 7 of STATUS is reserved (also rejects floating MISO) */
    }
    if (status != 0)
    {
        *status = rx[0];
    }
    if (in != 0)
    {
        for (i = 0U; i < count; i++)
        {
            in[i] = rx[i + 1U];
        }
    }
    return 1U;
}

static uint8_t Nrf24_WriteReg(uint8_t reg, uint8_t value)
{
    return Nrf24_Command((uint8_t)(NRF_W_REGISTER | reg), &value, 0, 1U, 0);
}

static uint8_t Nrf24_ReadReg(uint8_t reg, uint8_t *value)
{
    return Nrf24_Command(reg, 0, value, 1U, 0);
}

uint8_t Nrf24_Init(Nrf24Mode_t mode)
{
    static const uint8_t address[5] = NRF24_PIPE_ADDRESS;
    uint8_t config = (mode == NRF24_RX) ? 0x0FU : 0x0EU;
    uint8_t check;

    nrf_ready = 0U;
    nrf_mode = mode;
    SPIBus_Init();
    SPIBus_SetRadioEnable(0U);
    Board_DelayMs(100U);
    if (!Nrf24_WriteReg(NRF_R_CONFIG, 0x0CU) ||    /* power down, two-byte CRC */
        !Nrf24_WriteReg(NRF_R_EN_AA, 0x01U) ||
        !Nrf24_WriteReg(NRF_R_EN_RXADDR, 0x01U) ||
        !Nrf24_WriteReg(NRF_R_SETUP_AW, 0x03U) ||   /* 5-byte address */
        !Nrf24_WriteReg(NRF_R_SETUP_RETR, 0x23U) ||
        !Nrf24_WriteReg(NRF_R_RF_CH, NRF24_RF_CHANNEL) ||
        !Nrf24_WriteReg(NRF_R_RF_SETUP, 0x06U) ||   /* 1 Mbps, 0 dBm */
        !Nrf24_WriteReg(NRF_R_FEATURE, 0x00U) ||
        !Nrf24_WriteReg(NRF_R_DYNPD, 0x00U) ||
        !Nrf24_Command(NRF_W_REGISTER | NRF_R_RX_ADDR_P0, address, 0, 5U, 0) ||
        !Nrf24_Command(NRF_W_REGISTER | NRF_R_TX_ADDR, address, 0, 5U, 0) ||
        !Nrf24_WriteReg(NRF_R_RX_PW_P0, RADIO_FRAME_BYTES) ||
        !Nrf24_Command(NRF_FLUSH_RX, 0, 0, 0U, 0) ||
        !Nrf24_Command(NRF_FLUSH_TX, 0, 0, 0U, 0) ||
        !Nrf24_WriteReg(NRF_R_STATUS, NRF_RX_DR | NRF_TX_DS | NRF_MAX_RT) ||
        !Nrf24_WriteReg(NRF_R_CONFIG, config) ||
        !Nrf24_ReadReg(NRF_R_CONFIG, &check) || (check != config) ||
        !Nrf24_ReadReg(NRF_R_RF_CH, &check) || (check != NRF24_RF_CHANNEL))
    {
        return 0U;
    }
    Board_DelayMs(5U);
    if (mode == NRF24_RX)
    {
        SPIBus_SetRadioEnable(1U);
        Board_DelayUs(150U);
    }
    nrf_ready = 1U;
    return 1U;
}

Nrf24RxResult_t Nrf24_Receive(uint8_t frame[RADIO_FRAME_BYTES])
{
    uint8_t fifo;

    if ((nrf_ready == 0U) || (nrf_mode != NRF24_RX) ||
        !Nrf24_ReadReg(NRF_R_FIFO_STATUS, &fifo))
    {
        return NRF24_IO_ERROR;
    }
    if ((fifo & NRF_FIFO_RX_EMPTY) != 0U)
    {
        return NRF24_EMPTY;
    }
    /* Poll FIFO rather than RX_DR so clearing IRQ cannot hide another packet. */
    if (!Nrf24_Command(NRF_R_RX_PAYLOAD, 0, frame, RADIO_FRAME_BYTES, 0) ||
        !Nrf24_WriteReg(NRF_R_STATUS, NRF_RX_DR))
    {
        return NRF24_IO_ERROR;
    }
    return NRF24_FRAME;
}

uint8_t Nrf24_Send(const uint8_t frame[RADIO_FRAME_BYTES])
{
    uint32_t started;
    uint8_t status;

    if ((nrf_ready == 0U) || (nrf_mode != NRF24_TX) ||
        !Nrf24_WriteReg(NRF_R_STATUS, NRF_TX_DS | NRF_MAX_RT) ||
        !Nrf24_Command(NRF_FLUSH_TX, 0, 0, 0U, 0) ||
        !Nrf24_Command(NRF_W_TX_PAYLOAD, frame, 0, RADIO_FRAME_BYTES, 0))
    {
        return 0U;
    }
    SPIBus_SetRadioEnable(1U);
    Board_DelayUs(15U);
    SPIBus_SetRadioEnable(0U);
    started = Board_GetMicros();
    while ((uint32_t)(Board_GetMicros() - started) < NRF_TX_WAIT_US)
    {
        if (!Nrf24_Command(NRF_NOP, 0, 0, 0U, &status) || ((status & NRF_MAX_RT) != 0U))
        {
            break;
        }
        if ((status & NRF_TX_DS) != 0U)
        {
            (void)Nrf24_WriteReg(NRF_R_STATUS, NRF_TX_DS);
            return 1U;
        }
        Board_DelayUs(100U);
    }
    (void)Nrf24_WriteReg(NRF_R_STATUS, NRF_TX_DS | NRF_MAX_RT);
    (void)Nrf24_Command(NRF_FLUSH_TX, 0, 0, 0U, 0);
    return 0U;
}

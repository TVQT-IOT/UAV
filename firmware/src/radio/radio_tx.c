#include "radio_tx.h"

#include "board.h"
#include "nrf24.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

/* PA0 is only a button on the transmitter; on the UAV it is motor PWM. */
static uint8_t RadioTx_ButtonDown(void)
{
    return (uint8_t)(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == Bit_RESET);
}

void RadioTx_Run(void)
{
    GPIO_InitTypeDef gpio;
    RadioButton_t button;
    RadioButtonLevel_t level;
    RadioButtonLevel_t last_attempted = RADIO_BUTTON_SAFE;
    uint8_t frame[RADIO_FRAME_BYTES];
    uint8_t ack = 0U;
    uint8_t boot_safe = 1U;
    uint32_t seq = 0U;
    uint32_t boot_ms;
    uint32_t sent_ms;
    uint32_t now;

    if (Board_Init() == 0U)
    {
        for (;;) {}
    }
    Board_StatusLedInit();
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    gpio.GPIO_Pin = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &gpio);

    if (Nrf24_Init(NRF24_TX) == 0U)
    {
        for (;;)
        {
            Board_StatusLedSet((uint8_t)((Board_GetTick() / 100U) & 1U));
        }
    }
    now = Board_GetTick();
    RadioButton_Init(&button, RadioTx_ButtonDown(), now);
    boot_ms = now;
    sent_ms = now - RADIO_SEND_MS;
    for (;;)
    {
        now = Board_GetTick();
        level = RadioButton_Update(&button, RadioTx_ButtonDown(), now);
        if (boot_safe != 0U)
        {
            /* Give a receiver time to expire a pre-reset sequence before allowing input. */
            if ((uint32_t)(now - boot_ms) >= RADIO_TX_SAFE_MS)
            {
                boot_safe = 0U;
            }
            level = RADIO_BUTTON_SAFE;
        }
        if ((level != last_attempted) || ((uint32_t)(now - sent_ms) >= RADIO_SEND_MS))
        {
            sent_ms = now;
            last_attempted = level;
            Radio_FrameEncode(frame, seq++, level);
            ack = Nrf24_Send(frame);
        }
        Board_StatusLedSet(ack ? 1U : (uint8_t)((now / 250U) & 1U));
    }
}

#include "uart.h"

#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"
#include "uart_Cfg.h"

static uint8_t uart_initialized;

UART_Status_t UART_Init(uint32_t baud_rate)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;

    uart_initialized = 0U;
    if (baud_rate == 0U)
    {
        return UART_ERR_ARGUMENT;
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1,
                           ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    USART_StructInit(&uart);
    uart.USART_BaudRate = baud_rate;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &uart);
    USART_Cmd(USART1, ENABLE);

    uart_initialized = 1U;
    return UART_OK;
}

UART_Status_t UART_WriteChar(char character)
{
    uint32_t timeout = UART_TX_TIMEOUT;

    if (uart_initialized == 0U)
    {
        return UART_ERR_NOT_INITIALIZED;
    }

    while ((USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) &&
           (timeout > 0U))
    {
        timeout--;
    }
    if (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
        return UART_ERR_TIMEOUT;
    }

    USART_SendData(USART1, (uint16_t)(uint8_t)character);
    return UART_OK;
}

UART_Status_t UART_TryReadChar(char *character)
{
    if (uart_initialized == 0U)
    {
        return UART_ERR_NOT_INITIALIZED;
    }
    if (character == 0)
    {
        return UART_ERR_ARGUMENT;
    }
    if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == RESET)
    {
        return UART_ERR_NO_DATA;
    }

    *character = (char)(uint8_t)USART_ReceiveData(USART1);
    return UART_OK;
}

UART_Status_t UART_WriteString(const char *text)
{
    UART_Status_t status;

    if (text == 0)
    {
        return UART_ERR_ARGUMENT;
    }

    while (*text != '\0')
    {
        status = UART_WriteChar(*text);
        if (status != UART_OK)
        {
            return status;
        }
        text++;
    }

    return UART_OK;
}

UART_Status_t UART_WriteUInt32(uint32_t value)
{
    char digits[10];
    uint8_t digit_count = 0U;
    UART_Status_t status;

    do
    {
        digits[digit_count] = (char)('0' + (value % 10U));
        digit_count++;
        value /= 10U;
    }
    while (value != 0U);

    while (digit_count > 0U)
    {
        digit_count--;
        status = UART_WriteChar(digits[digit_count]);
        if (status != UART_OK)
        {
            return status;
        }
    }

    return UART_OK;
}

UART_Status_t UART_WriteInt32(int32_t value)
{
    uint32_t magnitude;
    UART_Status_t status;

    if (value < 0)
    {
        status = UART_WriteChar('-');
        if (status != UART_OK)
        {
            return status;
        }
        magnitude = (uint32_t)(-(value + 1)) + 1U;
    }
    else
    {
        magnitude = (uint32_t)value;
    }

    return UART_WriteUInt32(magnitude);
}

UART_Status_t UART_WriteFixed(float value, uint8_t decimal_places)
{
    static const uint32_t scales[] = {1U, 10U, 100U, 1000U};
    uint32_t scale;
    uint32_t scaled_value;
    uint32_t fraction;
    float magnitude;
    UART_Status_t status;

    if (decimal_places >= (uint8_t)(sizeof(scales) / sizeof(scales[0])))
    {
        return UART_ERR_ARGUMENT;
    }
    if (value != value)
    {
        return UART_WriteString("nan");
    }
    if ((value > 2147483.0f) || (value < -2147483.0f))
    {
        return UART_ERR_RANGE;
    }

    scale = scales[decimal_places];
    magnitude = (value < 0.0f) ? -value : value;
    scaled_value = (uint32_t)(magnitude * (float)scale + 0.5f);

    if (value < 0.0f)
    {
        status = UART_WriteChar('-');
        if (status != UART_OK)
        {
            return status;
        }
    }

    status = UART_WriteUInt32(scaled_value / scale);
    if ((status != UART_OK) || (decimal_places == 0U))
    {
        return status;
    }

    status = UART_WriteChar('.');
    if (status != UART_OK)
    {
        return status;
    }

    fraction = scaled_value % scale;
    while (decimal_places > 0U)
    {
        scale /= 10U;
        status = UART_WriteChar((char)('0' + (fraction / scale)));
        if (status != UART_OK)
        {
            return status;
        }
        fraction %= scale;
        decimal_places--;
    }

    return UART_OK;
}

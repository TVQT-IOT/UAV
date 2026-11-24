#ifndef UART_H
#define UART_H

#include <stdint.h>

typedef enum
{
    UART_OK = 0,
    UART_ERR_NOT_INITIALIZED,
    UART_ERR_TIMEOUT,
    UART_ERR_ARGUMENT,
    UART_ERR_RANGE,
    UART_ERR_NO_DATA
} UART_Status_t;

UART_Status_t UART_Init(uint32_t baud_rate);
UART_Status_t UART_TryReadChar(char *character);
UART_Status_t UART_WriteChar(char character);
UART_Status_t UART_WriteString(const char *text);
UART_Status_t UART_WriteUInt32(uint32_t value);
UART_Status_t UART_WriteInt32(int32_t value);
UART_Status_t UART_WriteFixed(float value, uint8_t decimal_places);

#endif

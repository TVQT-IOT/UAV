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

#define UART_RX_EVENT_STOP  0x01U
#define UART_RX_EVENT_ERROR 0x02U

typedef uint8_t (*UART_IsStopKey_t)(char character);
typedef void (*UART_OnStop_t)(void);

UART_Status_t UART_Init(uint32_t baud_rate);
/* Both callbacks execute in the RX interrupt and must not block. */
void UART_EnableControlRx(UART_IsStopKey_t is_stop_key, UART_OnStop_t on_stop);
/* Acknowledge a STOP/RX fault and discard input received before acknowledgement. */
uint8_t UART_TakeControlRxEvents(void);
void UART_DiscardRx(void);
UART_Status_t UART_TryReadChar(char *character);
UART_Status_t UART_TryReadTimedChar(char *character, uint32_t *received_ms);
UART_Status_t UART_WriteChar(char character);
UART_Status_t UART_WriteString(const char *text);
UART_Status_t UART_WriteUInt32(uint32_t value);
UART_Status_t UART_WriteInt32(int32_t value);
UART_Status_t UART_WriteFixed(float value, uint8_t decimal_places);

/* printf-style output (supports %d %u %x %s %f ...). */
UART_Status_t UART_Printf(const char *format, ...);
/* Free bytes in the TX ring buffer (use it to avoid blocking in fast loops). */
uint16_t UART_GetTxFree(void);
/* Wait until every queued byte has left the shifter. */
void UART_Flush(void);

#endif

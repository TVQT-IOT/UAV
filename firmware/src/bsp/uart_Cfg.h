#ifndef UART_CFG_H
#define UART_CFG_H

#define UART_BAUD_RATE             115200UL
#define UART_TELEMETRY_INTERVAL_MS 1000U
#define UART_TX_TIMEOUT            100000UL

/* Ring buffers (must be powers of two). TX/RX run from USART1 interrupt. */
#define UART_TX_BUFFER_SIZE        1024U
#define UART_RX_BUFFER_SIZE        128U
#define UART_PRINTF_BUFFER_SIZE    256U
#define UART_IRQ_PRIORITY          1U
#define UART_CONTROL_RX_BUDGET     16U

#endif

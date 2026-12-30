#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

typedef void (*Board_TickHook_t)(uint32_t now_ms);

uint8_t Board_Init(void);
void Board_StatusLedInit(void);
void Board_StatusLedSet(uint8_t on);
/* One optional 1 ms hook, called from SysTick. Must not block. */
void Board_SetTickHook(Board_TickHook_t hook);
void Board_DelayMs(uint32_t delay_ms);
void Board_DelayUs(uint32_t delay_us);
uint32_t Board_GetTick(void);
uint32_t Board_GetMicros(void);

#endif

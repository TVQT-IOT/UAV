#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

uint8_t Board_Init(void);
void Board_DelayMs(uint32_t delay_ms);
void Board_DelayUs(uint32_t delay_us);
uint32_t Board_GetTick(void);
uint32_t Board_GetMicros(void);

#endif

#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

uint8_t Board_Init(void);
void Board_DelayMs(uint32_t delay_ms);
uint32_t Board_GetTick(void);

#endif

#include "board.h"

#include "stm32f10x.h"

static volatile uint32_t board_tick_ms;

uint8_t Board_Init(void)
{
    SystemCoreClockUpdate();

    if ((SystemCoreClock < 1000U) ||
        (SysTick_Config(SystemCoreClock / 1000U) != 0U))
    {
        return 0U;
    }

    board_tick_ms = 0U;
    return 1U;
}

void SysTick_Handler(void)
{
    board_tick_ms++;
}

uint32_t Board_GetTick(void)
{
    return board_tick_ms;
}

void Board_DelayMs(uint32_t delay_ms)
{
    uint32_t start = Board_GetTick();

    while ((uint32_t)(Board_GetTick() - start) < delay_ms)
    {
    }
}

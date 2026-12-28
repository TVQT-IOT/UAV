#include "board.h"

#include "stm32f10x.h"

/*
 * The firmware uses the C library (vsnprintf, math). Make sure no ARM
 * semihosting call (BKPT 0xAB) is linked: it would hang the MCU when no
 * debugger is attached. The linker reports an error if one is still needed.
 */
#if defined(__CC_ARM)
#pragma import(__use_no_semihosting)
#elif defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)
__asm(".global __use_no_semihosting\n\t");
#endif

void _sys_exit(int return_code)
{
    (void)return_code;
    for (;;)
    {
    }
}

void _ttywrch(int character)
{
    (void)character;
}

char *_sys_command_string(char *command, int length)
{
    (void)length;
    return command;
}

static volatile uint32_t board_tick_ms;

uint8_t Board_Init(void)
{
    SystemCoreClockUpdate();

    if ((SystemCoreClock < 1000000U) ||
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

/*
 * Microsecond timestamp built from the 1 ms tick and the SysTick down-counter.
 * Must be called from thread mode (SysTick interrupt enabled).
 */
uint32_t Board_GetMicros(void)
{
    uint32_t ms_before;
    uint32_t ms_after;
    uint32_t counter;
    uint32_t reload = SysTick->LOAD + 1U;

    do
    {
        ms_before = board_tick_ms;
        counter = SysTick->VAL;
        ms_after = board_tick_ms;
    }
    while (ms_before != ms_after);

    return (ms_before * 1000U) +
           (((reload - 1U - counter) * 1000U) / reload);
}

void Board_DelayMs(uint32_t delay_ms)
{
    uint32_t start = Board_GetTick();

    while ((uint32_t)(Board_GetTick() - start) < delay_ms)
    {
    }
}

void Board_DelayUs(uint32_t delay_us)
{
    uint32_t start = Board_GetMicros();

    while ((uint32_t)(Board_GetMicros() - start) < delay_us)
    {
    }
}

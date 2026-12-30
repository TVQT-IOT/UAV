#include "board.h"

#include "stm32f10x.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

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
static Board_TickHook_t volatile board_tick_hook;

uint8_t Board_Init(void)
{
    SystemCoreClockUpdate();

    board_tick_ms = 0U;
    board_tick_hook = 0;
    if ((SystemCoreClock < 1000000U) ||
        (SysTick_Config(SystemCoreClock / 1000U) != 0U))
    {
        return 0U;
    }

    return 1U;
}

void Board_StatusLedInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
    gpio.GPIO_Pin = GPIO_Pin_13;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &gpio);
}

void Board_StatusLedSet(uint8_t on)
{
    GPIO_WriteBit(GPIOC, GPIO_Pin_13, (on != 0U) ? Bit_RESET : Bit_SET);
}

void Board_SetTickHook(Board_TickHook_t hook)
{
    board_tick_hook = hook;
}

void SysTick_Handler(void)
{
    Board_TickHook_t hook = board_tick_hook;
    uint32_t now = ++board_tick_ms;

    if (hook != 0)
    {
        hook(now);
    }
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

#include "bsp_tick.h"
#include "board_config.h"

static volatile uint32_t s_tick_ms = 0;

void BspTick_Init(void)
{
    s_tick_ms = 0;
    (void)SysTick_Config(SystemCoreClock / TICK_FREQ_HZ);
}

void SysTick_Handler(void)
{
    s_tick_ms++;
}

uint32_t BspTick_GetMs(void)
{
    return s_tick_ms;
}

void BspTick_DelayMs(uint32_t ms)
{
    uint32_t start = s_tick_ms;
    while ((uint32_t)(s_tick_ms - start) < ms)
    {
    }
}

#include "hal_time.h"
#include "bsp_tick.h"

void HalTime_Init(void)
{
    BspTick_Init();
}

uint32_t HalTime_GetMs(void)
{
    return BspTick_GetMs();
}

void HalTime_DelayMs(uint32_t ms)
{
    BspTick_DelayMs(ms);
}

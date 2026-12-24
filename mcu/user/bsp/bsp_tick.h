#ifndef BSP_TICK_H
#define BSP_TICK_H

#include <stdint.h>
#include "stm32f4xx.h"

/* 1 ms SysTick 时基（纯计数，不做业务） */
void BspTick_Init(void);
uint32_t BspTick_GetMs(void);
void BspTick_DelayMs(uint32_t ms);

#endif

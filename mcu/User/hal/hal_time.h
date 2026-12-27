#ifndef HAL_TIME_H
#define HAL_TIME_H

#include <stdint.h>

/* 时基抽象（1 ms） */
void HalTime_Init(void);
uint32_t HalTime_GetMs(void);
void HalTime_DelayMs(uint32_t ms);

#endif

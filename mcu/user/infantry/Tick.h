#ifndef __TICK_H
#define __TICK_H

#include "stm32f4xx.h"

/* ===== [新增] 1 ms SysTick 时基 + 精确延时（原名 Delay，和底库 delay.h 冲突，改名 Tick） ===== */
extern volatile uint32_t sys_ms;

void Tick_Init(void);               /* 启动 1 ms SysTick 中断 */
void Tick_ms(uint32_t ms);          /* 毫秒级延时 */
uint32_t Tick_Get(void);            /* 取当前毫秒计数 */

#endif

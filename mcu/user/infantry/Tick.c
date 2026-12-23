#include "Tick.h"

/* ===== [新增] 1 ms 时基 ===== */
volatile uint32_t sys_ms = 0;

void Tick_Init(void)
{
	SysTick_Config(SystemCoreClock / 1000);
}

void SysTick_Handler(void)
{
	sys_ms++;
}

void Tick_ms(uint32_t ms)
{
	uint32_t start = sys_ms;
	while ((sys_ms - start) < ms) {}
}

uint32_t Tick_Get(void)
{
	return sys_ms;
}

/* [新增] 兼容底库 mpu6500_driver 对 delay_ms 的引用
   （底库 library/atom/delay/delay.c 已从工程移除：它同样定义 SysTick_Handler，会重定义冲突） */
void delay_ms(uint16_t nms)
{
	Tick_ms((uint32_t)nms);
}

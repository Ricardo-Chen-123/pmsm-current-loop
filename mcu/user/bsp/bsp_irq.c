/**
 * @brief  Cortex-M4 异常与默认中断服务函数
 *
 * 本工程各外设的中断服务函数放在各自 bsp 模块中：
 *   SysTick_Handler     -> bsp_tick.c
 *   CAN1_RX0_IRQHandler -> bsp_can.c
 *   TIM1_UP_TIM10_IRQn  -> P2 接入（bsp_pwm.c，电流环控制节拍）
 * 这里只保留内核异常，异常时停在死循环便于调试器定位。
 */

#include "stm32f4xx.h"

void NMI_Handler(void)
{
    while (1)
    {
    }
}

void HardFault_Handler(void)
{
    while (1)
    {
    }
}

void MemManage_Handler(void)
{
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    while (1)
    {
    }
}

void DebugMon_Handler(void)
{
    while (1)
    {
    }
}

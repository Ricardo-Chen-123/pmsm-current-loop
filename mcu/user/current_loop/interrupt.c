/**
 * @brief  中断服务函数根据地（已清掉 RM 底库依赖）
 *
 * 原来这里的 EXTI2 / EXTI9_5 / USART3 / USART6 / UART7 / UART8 / CAN2_RX0 / TIM2
 * 都依赖底库 handle.h 的全局对象和 Driver_Bridge / Driver_Gyroscope，已删除。
 * 本工程实际使用的中断在各自的模块文件里：
 *   USART1_IRQHandler  → DBUS.c
 *   CAN1_RX0_IRQHandler→ CAN.c
 *   SysTick_Handler    → Tick.c
 */

#include "stm32f4xx.h"

void NMI_Handler(void) {
    while (1) {
    }
}

void HardFault_Handler(void) {
    while (1) {
    }
}

void MemManage_Handler(void) {
    while (1) {
    }
}

void BusFault_Handler(void) {
    while (1) {
    }
}

void UsageFault_Handler(void) {
    while (1) {
    }
}

void DebugMon_Handler(void) {
    while (1) {
    }
}

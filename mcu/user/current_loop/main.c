/*
 * 单电机 PMSM 电流环（STM32F427II，裸机 StdPeriph）
 * 已去掉麦轮底盘相关代码（DBUS 遥控 / 麦轮逆解 / 4 路速度环 / C620 CAN / 调试 GPIO）。
 * 现仅保留：USART2 调试输出（VOFA+）、1 ms SysTick 时基、PID 模块骨架。
 * 下一步：TIM1 三相互补 PWM + 死区、ADC 同步注入采样（ia/ib/vbus）、电角度（磁编码器）、电流环 PI。
 */
#include "UART.h"
#include "Tick.h"

int main(void)
{
    USART_INIT();
    USART_Puts("BOOT OK\r\n");
    Tick_Init();

    while (1)
    {
        /* TODO: 电流环（由 TIM1 更新中断或 10 kHz 定时任务驱动） */
        Tick_ms(1);
    }
}

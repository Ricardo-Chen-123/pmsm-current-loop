/*
 * 单电机 PMSM 电流环（STM32F427II，裸机 HAL，控制中断保留寄存器直写）
 * 架构：app / service / control / algo / hal / bsp / config
 * 本文件只做启动顺序与主循环，不放任何业务逻辑。
 */
#include "app_sched.h"
#include "app_sm.h"
#include "config.h"
#include "hal_angle.h"
#include "hal_comm.h"
#include "hal_pwm.h"
#include "hal_sense.h"
#include "hal_time.h"
#include "hal_wdg.h"
#include "srv_fault.h"
#include "srv_param.h"
#include "srv_report.h"
#include "srv_snapshot.h"

int main(void)
{
    /* 1. 时基与调试口最先可用 */
    HalTime_Init();
    HalComm_Init();
    HalComm_SendString("BOOT OK\r\n");

    /* 2. 硬件抽象初始化（当前 PWM/采样/角度为桩，P2 填实现） */
    HalPwm_Init();
    HalSense_Init();
    HalAngle_Init();
    HalWdg_Init(100u);

    /* 3. 服务层：参数双缓冲、故障管理（默认关 PWM）、控制快照缓冲 */
    SrvParam_Init();
    SrvFault_Init();
    SrvSnapshot_Init();

    /* 4. 应用层：状态机与后台调度 */
    App_Sm_Init();
    App_Sched_Init();
    SrvReport_Boot();

    /* 5. 主循环：只跑慢任务；电流环硬实时部分在 TIM1 中断中（P2 接入） */
    while (1)
    {
        App_Sched_Run();
        HalWdg_Refresh();
    }
}

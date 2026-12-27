#include "app_entry.h"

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
#include "srv_telem.h"

/*
 * 启动顺序与旧版 user/app/main.c 完全一致（HAL_Init / SystemClock_Config / MX_*_Init
 * 已由 CubeMX main() 先执行完）。注意此处 PWM 初始化后仍保持 MOE=0 关断状态。
 * 若需要 C620 CAN 回传，在合适的初始化位置调用一次 CAN_INIT()（会启动 CAN 接收中断）。
 */
void App_Boot(void)
{
    /* 1. 时基与调试口最先可用 */
    HalTime_Init();
    HalComm_Init();
    HalComm_SendString("BOOT OK\r\n");

    /* 2. 硬件抽象初始化（PWM 默认关断；采样/角度当前为桩，P2 填实现） */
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

    /* 5. 上位机串口命令与周期遥测（默认 JustFloat 6 通道、5ms 周期） */
    SrvTelem_Init();
}

void App_LoopStep(void)
{
    /* 主循环只跑慢任务；电流环硬实时部分后续在 TIM1 中断中（P3 接入） */
    App_Sched_Run();
    SrvTelem_Poll();
    HalWdg_Refresh();
}

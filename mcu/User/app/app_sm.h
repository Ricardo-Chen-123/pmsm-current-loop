#ifndef APP_SM_H
#define APP_SM_H

#include <stdbool.h>

/*
 * 应用状态机（1 ms 节拍驱动）：
 *   INIT -> IDLE -> CALIB -> ALIGN -> OPEN_LOOP -> CLOSED_LOOP
 *                        任何运行状态检测到故障 -> FAULT（锁存，需复位回 IDLE）
 *
 * P1 现行版本已删除在线参数地图标定（CALIB 状态编号保留作 ADC 零偏自检窗口）；
 * ALIGN/OPEN_LOOP 计时迁移仍为占位，接入 G4 TIM1 中断与注入组 ADC 后替换。
 */
typedef enum
{
    APP_STATE_INIT = 0,
    APP_STATE_IDLE,
    APP_STATE_CALIB,
    APP_STATE_ALIGN,
    APP_STATE_OPEN_LOOP,
    APP_STATE_CLOSED_LOOP,
    APP_STATE_FAULT
} AppState_t;

void App_Sm_Init(void);
void App_Sm_Tick1ms(void);

/* 请求运行/停止：停止时立即回 IDLE 并关 PWM */
void App_Sm_RequestRun(bool enable);

/* 故障复位：仅在 FAULT 状态且故障源已清除时返回 true 并回 IDLE */
bool App_Sm_RequestFaultReset(void);

AppState_t App_Sm_GetState(void);

/*
 * q 轴电流参考值存取（单位 A，后台/命令接口设置）。
 * 写入时自动按当前生效参数 i_limit_a 限幅；本接口只修改参考变量，不会自动开启 PWM
 * （是否运行由 START/STOP 状态机请求决定）。P3 接入 TIM1 电流环后由控制任务读取。
 */
void App_Sm_SetIqRef(float iq_ref_a);
float App_Sm_GetIqRef(void);

#endif

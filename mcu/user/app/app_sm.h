#ifndef APP_SM_H
#define APP_SM_H

#include <stdbool.h>

/*
 * 应用状态机（1 ms 节拍驱动）：
 *   INIT -> IDLE -> CALIB -> ALIGN -> OPEN_LOOP -> CLOSED_LOOP
 *                        任何运行状态检测到故障 -> FAULT（锁存，需复位回 IDLE）
 *
 * P0/P1 阶段：INIT->IDLE 为真实流程，其余迁移由占位算法/计时器驱动，
 * 实际硬件流程将在 P2/P3 接入 TIM1 中断与采样后替换对应 TODO。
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

#endif

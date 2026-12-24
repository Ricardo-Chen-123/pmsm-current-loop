#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>
#include <stdbool.h>

/*
 * TIM1 三相互补 PWM 驱动（P2 实现）：
 *   中心对齐 + 死区 + 更新中断作为 10 kHz 电流环节拍。
 * 当前为接口桩：只保存使能状态，不访问寄存器。
 */
void BspPwm_Init(void);
void BspPwm_SetDuty(float da, float db, float dc);   /* 0..1 上桥臂占空比 */
void BspPwm_Enable(bool en);
bool BspPwm_IsEnabled(void);

#endif

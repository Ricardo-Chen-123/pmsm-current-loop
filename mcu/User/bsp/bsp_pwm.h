#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>
#include <stdbool.h>

/*
 * TIM1 PWM 驱动（CubeMX 初始化 + 热路径寄存器直写，A 板单端 PA8/PA9/PE13）：
 *   参数由 CubeMX tim.c 配置（ARR 宏在 board_config.h）；上电默认 MOE=0 关断。
 *   下桥互补输出 A 板电调口未引出；更新中断与 BKIN 硬件刹车在 P3 补。
 */
void BspPwm_Init(void);
void BspPwm_SetDuty(float da, float db, float dc);   /* 0..1 上桥臂占空比 */
void BspPwm_Enable(bool en);
bool BspPwm_IsEnabled(void);

#endif

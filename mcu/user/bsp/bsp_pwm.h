#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>
#include <stdbool.h>

/*
 * TIM1 三相互补 PWM 驱动（P2 草案，已写寄存器配置，未上板验证）：
 *   中心对齐 + 死区 + 互补输出；引脚/死区/ARR 在 board_config.h。
 *   更新中断与 BKIN 硬件刹车尚未打开，接电流环时在 P3 补。
 */
void BspPwm_Init(void);
void BspPwm_SetDuty(float da, float db, float dc);   /* 0..1 上桥臂占空比 */
void BspPwm_Enable(bool en);
bool BspPwm_IsEnabled(void);

#endif

#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f4xx.h"                  // Device header

/* ===== [新增] 4 路 M3508/C620 速度环（下标：0=左上 1=左下 2=右下 3=右上） ===== */
void Motor_INIT(void);              /* PID 初始化 */
void Motor_Set_Speed(float *v);     /* 输入四轮线速度 m/s → 限速 → PID → CAN 0x200 */
void Motor_Debug(void);             /* 串口调试输出（每 20 拍一行） */

#endif

#ifndef HAL_ANGLE_H
#define HAL_ANGLE_H

#include <stdbool.h>

/* 转子位置抽象：输出机械角（rad）与机械角速度（rad/s） */
void HalAngle_Init(void);
bool HalAngle_Read(float *mech_rad, float *speed_rad_s);

#endif

#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdint.h>

/*
 * 转子位置/速度采样（P2 实现）。
 * 位置来源可以是磁编码器/ABZ 增量编码器，或由 FPGA 解算后经通信口给出，
 * 本模块统一输出机械角（rad）与机械角速度（rad/s）。
 */
void BspEncoder_Init(void);

/* 返回 1 = 数据有效；0 = 无效/未实现 */
uint8_t BspEncoder_Read(float *mech_rad, float *speed_rad_s);

#endif

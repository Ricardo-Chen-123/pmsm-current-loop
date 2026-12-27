#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>
#include "stm32f4xx.h"

/*
 * CAN1 与 C620 回传解析（句柄复用 CubeMX 的 hcan1）。
 * 注意：使用前需先调用一次 CAN_INIT() 完成过滤器配置与 HAL_CAN_Start()。
 */

extern volatile int16_t  motor_rpm[4];
extern volatile int16_t  motor_cur[4];     /* 电调回传的实际电流 */
extern volatile uint16_t motor_angle[4];   /* C620 回传转子机械角 0~8191 */

void CAN_INIT(void);
void CAN_Send_4(CAN_TypeDef *CANx, uint32_t id, int16_t c0, int16_t c1, int16_t c2, int16_t c3);

#endif

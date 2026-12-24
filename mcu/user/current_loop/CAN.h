#ifndef CAN_H
#define CAN_H

#include "stm32f4xx.h"                  // Device header

extern volatile int16_t motor_rpm[4];
extern volatile int16_t motor_cur[4];   /* [新增] 电调回传的实际电流 */
extern volatile uint16_t motor_angle[4]; /* [新增] C620 回传转子机械角 0~8191 */

void CAN_INIT(void);
void CAN_Send_4(CAN_TypeDef *CANx, uint32_t id, int16_t c0, int16_t c1, int16_t c2, int16_t c3);   /* [修改] id 改 uint32_t */

#endif

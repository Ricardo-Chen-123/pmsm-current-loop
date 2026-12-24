#ifndef HAL_PWM_H
#define HAL_PWM_H

#include <stdbool.h>

/* PWM 硬件抽象：上层只通过这几个接口操作三相桥臂 */
void HalPwm_Init(void);
void HalPwm_SetDuty(float da, float db, float dc);   /* 0..1 */
void HalPwm_Enable(bool en);
bool HalPwm_IsEnabled(void);

#endif

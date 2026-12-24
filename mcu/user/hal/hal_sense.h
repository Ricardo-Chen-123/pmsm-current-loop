#ifndef HAL_SENSE_H
#define HAL_SENSE_H

#include <stdbool.h>

/* 电流/母线电压采样抽象：输出已折算的 SI 单位（A / V） */
void HalSense_Init(void);
bool HalSense_ReadCurrents(float *ia, float *ib, float *ic);
bool HalSense_ReadVbus(float *vbus);

#endif

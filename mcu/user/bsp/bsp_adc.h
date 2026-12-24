#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

/*
 * 相电流与母线电压采样通道（P2 实现）。
 * 采样硬件方案待定：MCU 注入 ADC 或 由 FPGA 同步 AD7606 后经通信口读取，
 * 无论哪种方案都只在本模块内处理，向上只给已经折算好的 SI 单位值。
 */
void BspAdc_Init(void);

/* 返回 1 = 本次采样有效；0 = 无效/未实现（调用方不得用零值去闭环） */
uint8_t BspAdc_ReadCurrents(float *ia, float *ib, float *ic);
uint8_t BspAdc_ReadVbus(float *vbus);

#endif

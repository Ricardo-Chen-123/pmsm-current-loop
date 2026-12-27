#ifndef ALGO_CALIB_H
#define ALGO_CALIB_H

#include <stdbool.h>
#include "config.h"

/*
 * 自标定（P4 实现）：上电/运行前依次完成
 *   ADC 零漂 -> 电角度零位 -> 定子电阻/电感辨识 -> 提交参数。
 * 当前为占位实现：只走完一个很短的计时流程后返回完成。
 */
void AlgoCalib_Init(void);
bool AlgoCalib_Tick1ms(const CtlParams_t *cfg);   /* 返回 true = 标定完成 */

#endif

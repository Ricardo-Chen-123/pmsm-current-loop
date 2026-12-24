#ifndef ALGO_ADAPTIVE_H
#define ALGO_ADAPTIVE_H

#include "config.h"

/*
 * 自适应（P4 实现）：在线参数辨识/增益调度/扰动观测。
 * 在后台周期任务（100 ms）中运行，只读当前参数、不直接操作 PWM。
 */
void AlgoAdaptive_Init(void);
void AlgoAdaptive_Tick(const CtlParams_t *cfg);

#endif

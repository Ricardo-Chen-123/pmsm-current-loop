#ifndef ALGO_SELFTEST_H
#define ALGO_SELFTEST_H

/*
 * 自验证（P4 实现）：在电流环内注入阶跃/扫频激励，
 * 采集响应并计算上升时间、超调、带宽、THD 等指标。
 */
void AlgoSelfTest_Init(void);
void AlgoSelfTest_Tick(void);

#endif

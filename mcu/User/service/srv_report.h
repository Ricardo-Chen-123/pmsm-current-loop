#ifndef SRV_REPORT_H
#define SRV_REPORT_H

#include <stdint.h>

/* 调试/状态上报（当前走串口文本，后续接 VOFA+ 快照与上位机协议） */
void SrvReport_Boot(void);
void SrvReport_State(uint8_t state);
const char *SrvReport_StateName(uint8_t state);

#endif

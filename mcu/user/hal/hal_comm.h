#ifndef HAL_COMM_H
#define HAL_COMM_H

#include <stdint.h>

/* 调试/上位机通信抽象（当前走 USART2，后续可换 DMA 或 CAN） */
void HalComm_Init(void);
void HalComm_SendString(const char *s);
void HalComm_Printf(const char *fmt, ...);

#endif

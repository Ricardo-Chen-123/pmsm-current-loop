#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

/*
 * USART2 调试串口（PD5=TX / PD6=RX，115200 8N1，阻塞发送）。
 * 硬件：A 板 J18 预留串口排针；USB-TTL 的 RXD 接 PD5，GND 共地。
 */
void BspUart_Init(void);
void BspUart_PutChar(char ch);
void BspUart_Puts(const char *s);
void BspUart_SendBytes(const uint8_t *data, uint16_t len);

#endif

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

/*
 * USART2 调试/上位机串口（PD5=TX / PD6=RX，115200 8N1）。
 * 硬件：A 板 J18 预留串口排针；USB-TTL 的 RXD 接 PD5，GND 共地。
 *
 * 实现方式：SPSC 环形缓冲 + TXE/RXNE 中断非阻塞收发（不走 HAL_UART_Transmit 死等）。
 *   - BspUart_Puts / BspUart_SendBytes 写入 TX 环形缓冲后立即返回，中断逐字节排空；
 *     缓冲满时丢弃新字节（不阻塞控制/主循环），可用 BspUart_TxFree() 预判整帧空间。
 *   - RX 字节由中断放入 RX 环形缓冲，主循环调 BspUart_Read() 取走组行。
 *
 * 注意：USART2_IRQHandler 直接定义在 bsp_uart.c 中（当前 CubeMX .ioc 未开 USART2 全局中断，
 * 因此 stm32f4xx_it.c 中没有同名函数）。若日后在 CubeMX 中勾选 USART2 global interrupt，
 * 请删除 bsp_uart.c 内的 USART2_IRQHandler 定义，避免重复符号。
 */
void BspUart_Init(void);
void BspUart_PutChar(char ch);
void BspUart_Puts(const char *s);
void BspUart_SendBytes(const uint8_t *data, uint16_t len);

/* 当前 TX 环形缓冲剩余可写字节数 */
uint16_t BspUart_TxFree(void);

/* 从 RX 环形缓冲读出最多 max_len 字节，返回实际读到的字节数 */
uint16_t BspUart_Read(uint8_t *dst, uint16_t max_len);

/* 统计信息：TX 丢弃字节数与 RX 溢出丢弃字节数（用于诊断波特率/带宽不足） */
uint32_t BspUart_TxDropCount(void);
uint32_t BspUart_RxDropCount(void);

#endif

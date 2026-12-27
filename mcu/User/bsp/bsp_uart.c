#include "bsp_uart.h"

#include "usart.h"          /* CubeMX 生成：extern UART_HandleTypeDef huart2; */
#include "stm32f4xx_hal.h"

/*
 * USART2 调试串口（PD5=TX / PD6=RX，AF7，115200 8N1，阻塞发送）。
 * 初始化与 GPIO/时钟已由 CubeMX 的 MX_USART2_UART_Init()（usart.c）完成，
 * 本文件只保留发送接口，不再定义 HAL_UART_MspInit（避免与 usart.c 重复定义）。
 */

void BspUart_Init(void)
{
    /* 句柄 huart2 已由 main() 中的 MX_USART2_UART_Init() 初始化 */
}

void BspUart_PutChar(char ch)
{
    uint8_t byte = (uint8_t)ch;
    (void)HAL_UART_Transmit(&huart2, &byte, 1U, 100U);
}

void BspUart_Puts(const char *s)
{
    while (*s != '\0')
    {
        BspUart_PutChar(*s++);
    }
}

void BspUart_SendBytes(const uint8_t *data, uint16_t len)
{
    uint16_t i;
    if (data == 0)
    {
        return;
    }
    for (i = 0; i < len; i++)
    {
        BspUart_PutChar((char)data[i]);
    }
}

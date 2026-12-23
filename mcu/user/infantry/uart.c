#include "UART.h"

/* [修改] 改用 A 板 J18「预留蓝牙串口」4Pin 排针：pin4=USART2_TX(PD5), pin3=USART2_RX(PD6)
   接线：USB-TTL RXD -> J18 pin4(PD5)，TXD -> J18 pin3(PD6)（可只接 TXD 线），GND -> J18 pin2(PGND) */

void USART_INIT(void)
{
	GPIO_InitTypeDef GPIO_InitStruct;
	USART_InitTypeDef UART_InitStruct;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

	GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_5 | GPIO_Pin_6;
	GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF;
	GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_High_Speed;
	GPIO_InitStruct.GPIO_PuPd  = GPIO_PuPd_UP;
	GPIO_Init(GPIOD, &GPIO_InitStruct);

	GPIO_PinAFConfig(GPIOD, GPIO_PinSource5, GPIO_AF_USART2);
	GPIO_PinAFConfig(GPIOD, GPIO_PinSource6, GPIO_AF_USART2);

	UART_InitStruct.USART_BaudRate            = 115200;
	UART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	UART_InitStruct.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
	UART_InitStruct.USART_Parity              = USART_Parity_No;
	UART_InitStruct.USART_StopBits            = USART_StopBits_1;
	UART_InitStruct.USART_WordLength          = USART_WordLength_8b;
	USART_Init(USART2, &UART_InitStruct);

	USART_Cmd(USART2, ENABLE);
}

void USART_PutChar(char ch)
{
	while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET) {}
	USART_SendData(USART2, (uint8_t)ch);
}

void USART_Puts(const char *s)
{
	while (*s) USART_PutChar(*s++);
}

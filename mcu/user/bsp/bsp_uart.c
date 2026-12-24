#include "bsp_uart.h"

#include "stm32f4xx.h"

void BspUart_Init(void)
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

void BspUart_PutChar(char ch)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART2, (uint16_t)(uint8_t)ch);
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

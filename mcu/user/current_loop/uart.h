#ifndef UART_H
#define UART_H

#include "stm32f4xx.h"                  // Device header


void USART_INIT(void);
void USART_PutChar(char ch);
void USART_Puts(const char *s);

#endif
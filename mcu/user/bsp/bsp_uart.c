#include "bsp_uart.h"

#include "stm32f4xx_hal.h"

/*
 * USART2 调试串口（PD5=TX / PD6=RX，115200 8N1，阻塞发送）。
 * 初始化走 HAL：GPIO/时钟在 HAL_UART_MspInit() 中按句柄实例配置。
 */
static UART_HandleTypeDef s_huart2;

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance != USART2)
    {
        return;
    }

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &gpio);
}

void BspUart_Init(void)
{
    s_huart2.Instance = USART2;
    s_huart2.Init.BaudRate = 115200U;
    s_huart2.Init.WordLength = UART_WORDLENGTH_8B;
    s_huart2.Init.StopBits = UART_STOPBITS_1;
    s_huart2.Init.Parity = UART_PARITY_NONE;
    s_huart2.Init.Mode = UART_MODE_TX_RX;
    s_huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    s_huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    (void)HAL_UART_Init(&s_huart2);
}

void BspUart_PutChar(char ch)
{
    uint8_t byte = (uint8_t)ch;
    (void)HAL_UART_Transmit(&s_huart2, &byte, 1U, 100U);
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

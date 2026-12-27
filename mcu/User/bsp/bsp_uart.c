#include "bsp_uart.h"

#include "board_config.h"
#include "usart.h"          /* CubeMX 生成：extern UART_HandleTypeDef huart2; */
#include "stm32f4xx_hal.h"

/*
 * USART2 非阻塞收发实现（寄存器级 ISR + SPSC 环形缓冲）。
 * 初始化与 GPIO/时钟已由 CubeMX 的 MX_USART2_UART_Init()（usart.c）完成，
 * 本文件不定义 HAL_UART_MspInit（避免与 usart.c 重复定义），也不调用 HAL_UART_IRQHandler。
 *
 * 环形缓冲计数器采用 uint32_t 单调递增下标（用 & MASK 映射到槽位），
 * s_tx_head 只由生产者写，s_tx_tail 只由 ISR 写；所有下标更新均放在短 PRIMASK 临界区内，
 * 即使后台发送过程中被高优先级中断里的日志调用抢占也不会破坏队列。
 */

#define BSP_UART_TX_SIZE    2048u
#define BSP_UART_TX_MASK    (BSP_UART_TX_SIZE - 1u)
#define BSP_UART_RX_SIZE    512u
#define BSP_UART_RX_MASK    (BSP_UART_RX_SIZE - 1u)

#if ((BSP_UART_TX_SIZE & (BSP_UART_TX_SIZE - 1u)) != 0u) || \
    ((BSP_UART_RX_SIZE & (BSP_UART_RX_SIZE - 1u)) != 0u)
#error "BSP_UART buffer size must be power of two"
#endif

static uint8_t s_tx_buf[BSP_UART_TX_SIZE];
static uint8_t s_rx_buf[BSP_UART_RX_SIZE];
static volatile uint32_t s_tx_head = 0u;
static volatile uint32_t s_tx_tail = 0u;
static volatile uint32_t s_rx_head = 0u;
static volatile uint32_t s_rx_tail = 0u;
static volatile uint32_t s_tx_drop = 0u;
static volatile uint32_t s_rx_drop = 0u;

void BspUart_Init(void)
{
    uint32_t primask;

    /* 清掉上电期间可能残留的数据/过载标志（F4 读 SR 再读 DR 即清除） */
    (void)USART2->SR;
    (void)USART2->DR;

    primask = __get_PRIMASK();
    __disable_irq();
    s_tx_head = 0u;
    s_tx_tail = 0u;
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_tx_drop = 0u;
    s_rx_drop = 0u;
    __set_PRIMASK(primask);

    HAL_NVIC_SetPriority(USART2_IRQn, BOARD_IRQ_PRIO_UART, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    USART2->CR1 |= USART_CR1_RXNEIE;
}

void BspUart_SendBytes(const uint8_t *data, uint16_t len)
{
    uint32_t primask;
    uint32_t head;
    uint32_t tail;
    uint32_t free_cnt;
    uint16_t i;
    uint16_t n;

    if (data == 0 || len == 0u)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    head = s_tx_head;
    tail = s_tx_tail;
    free_cnt = (uint32_t)BSP_UART_TX_SIZE - (head - tail);
    if ((uint32_t)len > free_cnt)
    {
        n = (uint16_t)free_cnt;
        s_tx_drop += (uint32_t)(len - n);
    }
    else
    {
        n = len;
    }

    for (i = 0u; i < n; i++)
    {
        s_tx_buf[(head + i) & BSP_UART_TX_MASK] = data[i];
    }
    s_tx_head = head + n;

    /* 打开 TXE 中断，触发 ISR 开始发送 */
    USART2->CR1 |= USART_CR1_TXEIE;

    __set_PRIMASK(primask);
}

void BspUart_PutChar(char ch)
{
    uint8_t byte = (uint8_t)ch;
    BspUart_SendBytes(&byte, 1u);
}

void BspUart_Puts(const char *s)
{
    uint16_t len = 0u;

    if (s == 0)
    {
        return;
    }
    while (s[len] != '\0' && len < 0xFFFFu)
    {
        len++;
    }
    BspUart_SendBytes((const uint8_t *)s, len);
}

uint16_t BspUart_TxFree(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t used;

    __disable_irq();
    used = s_tx_head - s_tx_tail;
    __set_PRIMASK(primask);

    return (uint16_t)((used >= BSP_UART_TX_SIZE) ? 0u : (BSP_UART_TX_SIZE - used));
}

uint16_t BspUart_Read(uint8_t *dst, uint16_t max_len)
{
    uint32_t primask;
    uint32_t tail;
    uint32_t avail;
    uint16_t i;
    uint16_t n;

    if (dst == 0 || max_len == 0u)
    {
        return 0u;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    tail = s_rx_tail;
    avail = s_rx_head - tail;
    n = ((uint32_t)max_len < avail) ? max_len : (uint16_t)avail;
    for (i = 0u; i < n; i++)
    {
        dst[i] = s_rx_buf[(tail + i) & BSP_UART_RX_MASK];
    }
    s_rx_tail = tail + n;
    __set_PRIMASK(primask);

    return n;
}

uint32_t BspUart_TxDropCount(void)
{
    return s_tx_drop;
}

uint32_t BspUart_RxDropCount(void)
{
    return s_rx_drop;
}

/*
 * USART2 中断服务函数（直接定义在此处，见 bsp_uart.h 顶部注释）。
 * 注意 F4 寄存器语义：
 *   - 读 SR 后读 DR 可同时清 RXNE / ORE / FE / NE / PE；
 *   - 写 DR 会自动清 TXE 标志，队列发空时关闭 TXEIE，避免空转中断。
 */
void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;

    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u)
    {
        uint8_t b = (uint8_t)(USART2->DR & 0xFFu);
        if ((sr & USART_SR_RXNE) != 0u)
        {
            uint32_t next = s_rx_head + 1u;
            if ((next - s_rx_tail) > BSP_UART_RX_SIZE)
            {
                s_rx_drop++;
            }
            else
            {
                s_rx_buf[s_rx_head & BSP_UART_RX_MASK] = b;
                s_rx_head = next;
            }
        }
    }

    if ((sr & USART_SR_TXE) != 0u)
    {
        if (s_tx_tail != s_tx_head)
        {
            uint8_t b = s_tx_buf[s_tx_tail & BSP_UART_TX_MASK];
            s_tx_tail++;
            USART2->DR = (uint32_t)b;
        }
        else
        {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

#include "bsp_can.h"

#include "stm32f4xx_hal.h"
#include "board_config.h"

/*
 * CAN1（PD0=RX / PD1=TX，1 Mbps）与 C620 电调回传解析（原底盘模块迁入，HAL 版）。
 * 初始化与收发走 HAL；中断入口 CAN1_RX0_IRQHandler -> HAL_CAN_IRQHandler。
 */

#define BSP_CAN_PRESCALER   3U
#define BSP_CAN_BS1         CAN_BS1_9TQ
#define BSP_CAN_BS2         CAN_BS2_5TQ

static CAN_HandleTypeDef s_hcan1;

volatile int16_t motor_rpm[4];
volatile int16_t motor_cur[4];
volatile uint16_t motor_angle[4];   /* C620 回传转子机械角 0~8191 */

void HAL_CAN_MspInit(CAN_HandleTypeDef *hcan)
{
    GPIO_InitTypeDef gpio = {0};

    if (hcan->Instance != CAN1)
    {
        return;
    }

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &gpio);
}

void CAN_INIT(void)
{
    CAN_FilterTypeDef filter = {0};

    s_hcan1.Instance = CAN1;
    s_hcan1.Init.Prescaler = BSP_CAN_PRESCALER;
    s_hcan1.Init.Mode = CAN_MODE_NORMAL;
    s_hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
    s_hcan1.Init.TimeSeg1 = BSP_CAN_BS1;
    s_hcan1.Init.TimeSeg2 = BSP_CAN_BS2;
    s_hcan1.Init.TimeTriggeredMode = DISABLE;
    s_hcan1.Init.AutoBusOff = ENABLE;          /* 自动离线恢复；不接电调时也保持可恢复 */
    s_hcan1.Init.AutoWakeUp = DISABLE;
    s_hcan1.Init.AutoRetransmission = ENABLE;  /* 原 SPL：CAN_NART = DISABLE */
    s_hcan1.Init.ReceiveFifoLocked = DISABLE;
    s_hcan1.Init.TransmitFifoPriority = DISABLE;
    if (HAL_CAN_Init(&s_hcan1) != HAL_OK)
    {
        return;
    }

    /* 全通过：32 位掩码全 0，FIFO0 */
    filter.FilterBank = 0U;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0U;
    filter.FilterIdLow = 0U;
    filter.FilterMaskIdHigh = 0U;
    filter.FilterMaskIdLow = 0U;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    if (HAL_CAN_ConfigFilter(&s_hcan1, &filter) != HAL_OK)
    {
        return;
    }

    if (HAL_CAN_Start(&s_hcan1) != HAL_OK)
    {
        return;
    }
    if (HAL_CAN_ActivateNotification(&s_hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        return;
    }

    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, BOARD_IRQ_PRIO_CAN, 0U);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
}

void CAN_Send_4(CAN_TypeDef *CANx, uint32_t id, int16_t c0, int16_t c1, int16_t c2, int16_t c3)
{
    CAN_TxHeaderTypeDef tx = {0};
    uint8_t data[8];
    uint32_t mailbox;
    uint32_t to;

    if (CANx != CAN1)
    {
        return;   /* 当前只初始化 CAN1 */
    }

    tx.StdId = 0U;
    tx.ExtId = 0U;
    if (id <= 0x7FFUL)
    {
        tx.StdId = id;
        tx.IDE = CAN_ID_STD;
    }
    else
    {
        tx.ExtId = id;
        tx.IDE = CAN_ID_EXT;
    }
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8U;
    tx.TransmitGlobalTime = DISABLE;

    data[0] = (uint8_t)((uint16_t)c0 >> 8);
    data[1] = (uint8_t)((uint16_t)c0 & 0xFFU);
    data[2] = (uint8_t)((uint16_t)c1 >> 8);
    data[3] = (uint8_t)((uint16_t)c1 & 0xFFU);
    data[4] = (uint8_t)((uint16_t)c2 >> 8);
    data[5] = (uint8_t)((uint16_t)c2 & 0xFFU);
    data[6] = (uint8_t)((uint16_t)c3 >> 8);
    data[7] = (uint8_t)((uint16_t)c3 & 0xFFU);

    if (HAL_CAN_AddTxMessage(&s_hcan1, &tx, data, &mailbox) != HAL_OK)
    {
        return;   /* 邮箱满就丢这帧，下一拍再发 */
    }

    /* 超时计数与 SPL 版一致：空转约几 ms 内退出 */
    for (to = 0U; to < 50000U; to++)
    {
        if (HAL_CAN_IsTxMessagePending(&s_hcan1, mailbox) == 0U)
        {
            break;
        }
    }
}

void CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&s_hcan1);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx = {0};
    uint8_t data[8];
    uint8_t idx;

    if (hcan->Instance != CAN1)
    {
        return;
    }
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx, data) != HAL_OK)
    {
        return;
    }

    if ((rx.IDE == CAN_ID_STD) && (rx.StdId >= 0x201U) && (rx.StdId <= 0x204U))
    {
        idx = (uint8_t)(rx.StdId - 0x201U);
        motor_angle[idx] = (uint16_t)((((uint16_t)data[0] << 8) | (uint16_t)data[1]) & 0x1FFFU);
        motor_rpm[idx] = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
        motor_cur[idx] = (int16_t)(((uint16_t)data[4] << 8) | (uint16_t)data[5]);
    }
}

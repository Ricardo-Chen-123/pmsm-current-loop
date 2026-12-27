#include "bsp_can.h"

#include <stdbool.h>

#include "can.h"            /* CubeMX 生成：extern CAN_HandleTypeDef hcan1; */
#include "stm32f4xx_hal.h"
#include "board_config.h"

/*
 * CAN1（PD0=RX / PD1=TX，AF9，1 Mbps）与 C620 电调回传解析。
 *   - MX_CAN1_Init()（can.c）负责时钟/GPIO/HAL_CAN_Init 与 RX0 NVIC 使能；
 *     本文件不再定义 HAL_CAN_MspInit 或 CAN1_RX0_IRQHandler（分别在 can.c / stm32f4xx_it.c），
 *     避免重复定义。
 *   - CAN_INIT() 只补 GUI 未覆盖的运行前步骤：全通过过滤器 + HAL_CAN_Start + 开 RX FIFO0 通知。
 *   - CAN1_RX0_IRQHandler（it.c）-> HAL_CAN_IRQHandler(&hcan1) -> 下面回调解析 0x201~0x204。
 */

volatile int16_t  motor_rpm[4];
volatile int16_t  motor_cur[4];
volatile uint16_t motor_angle[4];

static bool s_can_started = false;

void CAN_INIT(void)
{
    CAN_FilterTypeDef filter = {0};

    if (s_can_started)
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
    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
    {
        return;
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        return;
    }
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        return;
    }

    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, BOARD_IRQ_PRIO_CAN, 0U);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    s_can_started = true;
}

void CAN_Send_4(CAN_TypeDef *CANx, uint32_t id, int16_t c0, int16_t c1, int16_t c2, int16_t c3)
{
    CAN_TxHeaderTypeDef tx = {0};
    uint8_t data[8];
    uint32_t mailbox;
    uint32_t to;

    if (CANx != CAN1)
    {
        return;   /* 当前只使用 CAN1 */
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

    if (HAL_CAN_AddTxMessage(&hcan1, &tx, data, &mailbox) != HAL_OK)
    {
        return;   /* 邮箱满或未 CAN_INIT 启动时直接丢这帧 */
    }

    for (to = 0U; to < 50000U; to++)
    {
        if (HAL_CAN_IsTxMessagePending(&hcan1, mailbox) == 0U)
        {
            break;
        }
    }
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

#include "bsp_can.h"


void CAN_INIT(void)
{
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
	
	
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_Init(GPIOD, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOD, GPIO_PinSource0, GPIO_AF_CAN1);
	GPIO_PinAFConfig(GPIOD, GPIO_PinSource1, GPIO_AF_CAN1);

	CAN_InitTypeDef CAN_InitStructure;
	
	CAN_InitStructure.CAN_ABOM = ENABLE;   /* [修改] 自动离线恢复；DISABLE 时没接电调会一直离线 */
	CAN_InitStructure.CAN_AWUM = DISABLE;
  CAN_InitStructure.CAN_BS1 = CAN_BS1_9tq;
	CAN_InitStructure.CAN_BS2 = CAN_BS2_5tq;
	CAN_InitStructure.CAN_Mode      = CAN_Mode_Normal;
	CAN_InitStructure.CAN_NART      = DISABLE;
	CAN_InitStructure.CAN_Prescaler = 3;
	CAN_InitStructure.CAN_RFLM      = DISABLE;
	CAN_InitStructure.CAN_SJW       = CAN_SJW_1tq;
	CAN_InitStructure.CAN_TTCM      = DISABLE;
	CAN_InitStructure.CAN_TXFP      = DISABLE;
	CAN_Init(CAN1, &CAN_InitStructure);
	
	CAN_FilterInitTypeDef CAN_FilterInitStructure;
	
	CAN_FilterInitStructure.CAN_FilterActivation     = ENABLE;
	CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;
	CAN_FilterInitStructure.CAN_FilterIdHigh         = 0x0000;
	CAN_FilterInitStructure.CAN_FilterIdLow          = 0x0000;
	CAN_FilterInitStructure.CAN_FilterMaskIdHigh     = 0x0000;
	CAN_FilterInitStructure.CAN_FilterMaskIdLow      = 0x0000;
	CAN_FilterInitStructure.CAN_FilterMode           = CAN_FilterMode_IdMask;
	CAN_FilterInitStructure.CAN_FilterNumber         = 0;
	CAN_FilterInitStructure.CAN_FilterScale          = CAN_FilterScale_32bit;
	CAN_FilterInit(&CAN_FilterInitStructure);

  NVIC_InitTypeDef NVIC_InitStructure;
   
	NVIC_InitStructure.NVIC_IRQChannel                   = CAN1_RX0_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
	NVIC_Init(&NVIC_InitStructure);
	CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);

}

void CAN_Send_4(CAN_TypeDef *CANx, uint32_t id, int16_t c0, int16_t c1, int16_t c2, int16_t c3)
{
	CanTxMsg msg;
	uint8_t mb;
	uint32_t to;

	/* ===== [修改] 先都清零，避免未初始化字段写进寄存器 ===== */
	msg.StdId = 0;
	msg.ExtId = 0;

  if (id <= 0x7FF) 
	{
		msg.StdId = id;
		msg.IDE   = CAN_Id_Standard;
  } 
	else 
	{
		msg.ExtId = id;
		msg.IDE   = CAN_Id_Extended;
  }
	
	msg.RTR   = CAN_RTR_Data;
	msg.DLC   = 0x08;
	
	msg.Data[0] = (uint8_t)(c0 >> 8); msg.Data[1] = (uint8_t)(c0 & 0xFF);
	msg.Data[2] = (uint8_t)(c1 >> 8); msg.Data[3] = (uint8_t)(c1 & 0xFF);
	msg.Data[4] = (uint8_t)(c2 >> 8); msg.Data[5] = (uint8_t)(c2 & 0xFF);
	msg.Data[6] = (uint8_t)(c3 >> 8); msg.Data[7] = (uint8_t)(c3 & 0xFF);

	mb = CAN_Transmit(CANx, &msg);   /* [修改] 原来硬编码 CAN1，改为用参数 CANx */
	if (mb == CAN_TxStatus_NoMailBox) return;          /* 邮箱满就丢这帧，下一拍再发 */

	/* [修改] 超时计数放大到 50000（空转约几 ms 内退出），避免还没发完就退出 */
	for (to = 0; to < 50000; to++) {
			if (CAN_TransmitStatus(CANx, mb) == CAN_TxStatus_Ok) break;
	}

}

volatile int16_t motor_rpm[4];
volatile int16_t motor_cur[4];
volatile uint16_t motor_angle[4];   /* C620 回传转子机械角 0~8191 */

void CAN1_RX0_IRQHandler(void)
{
	CanRxMsg rx;
	if (CAN_GetITStatus(CAN1, CAN_IT_FMP0) == RESET) return;
	CAN_Receive(CAN1, CAN_FIFO0, &rx);

	if (rx.StdId >= 0x201 && rx.StdId <= 0x204) {
		uint8_t idx = (uint8_t)(rx.StdId - 0x201);
		motor_angle[idx] = (uint16_t)((((uint16_t)rx.Data[0] << 8) | rx.Data[1]) & 0x1FFF); /* 0~8191 机械角 */
		motor_rpm[idx] = (int16_t)((rx.Data[2] << 8) | rx.Data[3]);   /* 大端 rpm */
		motor_cur[idx] = (int16_t)((rx.Data[4] << 8) | rx.Data[5]);
	}
}



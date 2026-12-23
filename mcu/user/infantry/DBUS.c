#include "DBUS.h"
#include "Tick.h"           /* [新增] sys_ms */
#include "math.h"           /* [新增] sqrtf */

#define DBUS_TIMEOUT 100u   /* [新增] 超过 100 ms 没收到新帧就认为断联 */

volatile uint8_t ReceiveBuff[18];
volatile DBUS_t RemoteData;
volatile uint32_t dbus_last_frame_ms = 0;   /* [新增] 最近一次收到完整帧的时间 */

void DBUS_INIT(void)
{
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2,ENABLE);
  
	
	GPIO_InitTypeDef GPIO_InitStruct;

	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_7;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_InitStruct.GPIO_Speed = GPIO_High_Speed;
	GPIO_Init(GPIOB,&GPIO_InitStruct);

	GPIO_PinAFConfig(GPIOB,GPIO_PinSource7,GPIO_AF_USART1);
	
	                                                               
	USART_InitTypeDef UART_InitStruct;
	UART_InitStruct.USART_BaudRate = 100000;
	UART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	UART_InitStruct.USART_Mode = USART_Mode_Rx;
	UART_InitStruct.USART_Parity = USART_Parity_No;
	UART_InitStruct.USART_StopBits = USART_StopBits_1;
	UART_InitStruct.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART1,&UART_InitStruct);
	
	NVIC_InitTypeDef NVIC_InitStruct;
	NVIC_InitStruct.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStruct);
	
	USART_Cmd(USART1,ENABLE);
	
	USART_ITConfig(USART1,USART_IT_IDLE,ENABLE);
	
	DMA_InitTypeDef DMA2_InitStruct;
	DMA2_InitStruct.DMA_Channel = DMA_Channel_4;
	DMA2_InitStruct.DMA_PeripheralBaseAddr = (uint32_t)&USART1 -> DR;
	DMA2_InitStruct.DMA_Memory0BaseAddr = (uint32_t)ReceiveBuff;
	DMA2_InitStruct.DMA_DIR = DMA_DIR_PeripheralToMemory;
	DMA2_InitStruct.DMA_BufferSize = 18;
	DMA2_InitStruct.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	DMA2_InitStruct.DMA_MemoryInc = DMA_MemoryInc_Enable;
	DMA2_InitStruct.DMA_Mode = DMA_Mode_Normal;
	DMA2_InitStruct.DMA_Priority = DMA_Priority_Medium;
	DMA2_InitStruct.DMA_FIFOMode = DMA_FIFOMode_Disable;
	DMA2_InitStruct.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
	DMA2_InitStruct.DMA_MemoryBurst =DMA_MemoryBurst_Single;
	DMA2_InitStruct.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
  DMA2_InitStruct.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
  /* ===== [修改] 补上 FIFO 阈值，避免结构体未初始化字段写进寄存器 ===== */
  DMA2_InitStruct.DMA_FIFOThreshold      = DMA_FIFOThreshold_1QuarterFull;
	DMA_Init(DMA2_Stream2,&DMA2_InitStruct);
	
	DMA_Cmd(DMA2_Stream2,ENABLE);
	USART_DMACmd(USART1,USART_DMAReq_Rx,ENABLE);


}


void USART1_IRQHandler(void)
{
	/* ===== [修改] 先读 SR 再读 DR 才能清 IDLE；只有 IDLE 中断才处理 ===== */
	
	(void)USART1->DR;
  uint16_t sr = USART1->SR;
	
	if ((sr & USART_FLAG_IDLE) == 0) return;

	DMA_Cmd(DMA2_Stream2, DISABLE);
	
	DMA_ClearFlag(DMA2_Stream2, DMA_FLAG_TCIF2 | DMA_FLAG_TEIF2 |
	                            DMA_FLAG_DMEIF2 | DMA_FLAG_FEIF2);

	/* ===== [新增] 收满 18 字节才解析，半帧直接丢弃 ===== */
	if (DMA_GetCurrDataCounter(DMA2_Stream2) == 0)
	{
		RemoteData.r2 = (ReceiveBuff[0]      | ReceiveBuff[1] << 8)               & 0x07FF;
		RemoteData.r1 = (ReceiveBuff[1] >> 3 | ReceiveBuff[2] << 5)               & 0x07FF;
		RemoteData.l1 = (ReceiveBuff[2] >> 6 | ReceiveBuff[3] << 2 |
		                 ReceiveBuff[4] << 10)                                    & 0x07FF;
		RemoteData.l2 = (ReceiveBuff[4] >> 1 | ReceiveBuff[5] << 7)               & 0x07FF;

		RemoteData.SwitchL = ((ReceiveBuff[5] >> 4) & 0x000C) >> 2;
		RemoteData.SwitchR = (ReceiveBuff[5] >> 4) & 0x0003;

		dbus_last_frame_ms = sys_ms;   /* [新增] 记录最新一帧时间，断联保护用 */
	}

	DMA_SetCurrDataCounter(DMA2_Stream2, 18);
	DMA_Cmd(DMA2_Stream2, ENABLE);
}

/* ===== [新增] 摇杆原始值归一化：±1 + 死区 + 无效值保护 ===== */
static float DBUS_Norm(int16_t raw)
{
	float f;
	if (raw < 100 || raw > 1947) return 0.0f;
	if (raw > 1024 - 30 && raw < 1024 + 30) return 0.0f;   /* 死区 */
	f = (raw - 1024) / 660.0f;
	if (f >  1.0f) f =  1.0f;
	if (f < -1.0f) f = -1.0f;
	return f;
}

/* ===== [新增] 取底盘目标速度：左纵→前后、左横→左右、右横→自转，含断联保护和斜推合成限幅 ===== */
void DBUS_GetVelocity(float *vx, float *vy, float *vw)
{
	float x, y, w, n;

	x =  DBUS_Norm(RemoteData.l1) * 1.5f;   /* 左摇杆纵 → 前后 */
	y =  DBUS_Norm(RemoteData.l2) * 1.5f;   /* 左摇杆横 → 左右 */
	w = -DBUS_Norm(RemoteData.r2) * 1.5f;   /* 右摇杆横 → 自转 */

	/* 断联保护：超过 100 ms 没新帧就全部清零，防止按最后一帧跑飞 */
	if ((sys_ms - dbus_last_frame_ms) > DBUS_TIMEOUT)
	{
		x = 0.0f; y = 0.0f; w = 0.0f;
	}

	/* 斜推合成限幅：|v| 不超过 1 */
	n = x * x + y * y;
	if (n > 1.0f)
	{
		n = sqrtf(n);
		x /= n;
		y /= n;
	}

	*vx = x;
	*vy = y;
	*vw = w;
}

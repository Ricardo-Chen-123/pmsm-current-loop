#include "Motor.h"
#include "CAN.h"
#include "PID.h"
#include "UART.h"
#include "stdio.h"

/* ===== [新增] 速度环参数 ===== */
#define WHEEL_R      0.076f    /* 轮子半径 m */
#define GEAR_RATIO   19.2f     /* M3508 减速比 */
#define RPM_MAX      1000.0f    /* 单轮目标转速上限 rpm（限速，先压到 300 试） */
#define CUR_MAX      10000      /* 电流输出上限（C620 量程 ±16384） */
#define DEBUG_DIV    20u       /* 每 20 拍发一次串口调试数据 */

static PID_TYPE pid[4];        /* 4 路速度环 PID：0=左上 1=左下 2=右下 3=右上 */
static int16_t  cur_cmd[4];    /* 本拍发给电调的电流，调试串口也读它 */

/* ===== [新增] 4 路 PID 初始化：增量式 PI，i 必须给非零值（i=0 时输出只有一次 p*e，之后不变，带不动电机） ===== */
/* ===== [修改] 试验 D 项：第 4 个参数为 d，先给 2.0f；想退回 PI 改成 0.0f ===== */


void Motor_INIT(void)
{
	int i;
	for (i = 0; i < 4; i++)
		PID_INIT(&pid[i], 2.25f, 0.03f, 2.0f);
}

/* ===== [新增] 线速度 → 电机 rpm → 限速 → PID → 电流限幅 → CAN 0x200 ===== */
void Motor_Set_Speed(float *v)
{
	int i;

	for (i = 0; i < 4; i++)
	{
		float rpm = v[i] / WHEEL_R * 9.5493f * GEAR_RATIO;   /* m/s → 电机 rpm */

		if (rpm >  RPM_MAX) rpm =  RPM_MAX;
		if (rpm < -RPM_MAX) rpm = -RPM_MAX;

		cur_cmd[i] = (int16_t)PID_Increment_CALCULATE(&pid[i], rpm, (float)motor_rpm[i]);

		if (cur_cmd[i] >  CUR_MAX) cur_cmd[i] =  CUR_MAX;
		if (cur_cmd[i] < -CUR_MAX) cur_cmd[i] = -CUR_MAX;
	}

	CAN_Send_4(CAN1, 0x200, cur_cmd[0], cur_cmd[1], cur_cmd[2], cur_cmd[3]);
}

/* ===== [新增] 串口调试（VOFA+ FireWater，115200） ===== */
void Motor_Debug(void)
{
	static uint32_t tx_cnt = 0;
	char buf[96];

	if (++tx_cnt >= DEBUG_DIV)
	{
		tx_cnt = 0;
		sprintf(buf, "tar:%d,fb:%d,cur:%d\r\n",
		        (int)pid[0].target, (int)motor_rpm[0], (int)cur_cmd[0]);
		USART_Puts(buf);
	}
}

#include "UART.h"
#include "DBUS.h"
#include "Chassis.h"
#include "CAN.h"
#include "Motor.h"      /* [新增] 电机速度环 */
#include "GPIO.h"
#include "Tick.h"       /* [新增] 1 ms 时基 */

#define LED_NUM 8

int main(void)
{
	float vx, vy, vw, v[4];

	DBUS_INIT();
	Chassis_INIT(&ChassisDATA);
	CAN_INIT();
	GPIO_INIT();
	USART_INIT();
	USART_Puts("BOOT OK\r\n");   /* [新增] 上电横幅：VOFA 里看到它说明固件+接线+TTL 都通 */
	Motor_INIT();
	Tick_Init();        /* [新增] 1 ms SysTick */
	      

	while (1)
	{
		DBUS_GetVelocity(&vx, &vy, &vw);          
		Chassis_UPDATE(&ChassisDATA, vx, vy, vw); 
		Chassis_Solve_Speed(&ChassisDATA, v);     
		Motor_Set_Speed(v);                       
		Motor_Debug();                            
		Tick_ms(1);                               
	}
}

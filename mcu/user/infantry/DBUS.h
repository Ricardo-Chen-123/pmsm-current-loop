#ifndef  DBUS_H
#define  DBUS_H

#include "stm32f4xx.h"                  // Device header

typedef struct
{
	int16_t l1,l2;
	int16_t r1,r2;
	uint8_t SwitchL,SwitchR;
}DBUS_t;

extern volatile DBUS_t RemoteData;
extern volatile uint32_t dbus_last_frame_ms;   /* [新增] 最近一次收到完整帧的时间(ms) */

void DBUS_INIT(void);
void DBUS_GetVelocity(float *vx, float *vy, float *vw);   /* [新增] 摇杆 → 底盘速度 */



#endif

#ifndef CHASSIS_H
#define CHASSIS_H

#include "stm32f4xx.h"                  // Device header
#include "PID.h"

#define CHASSIS_A	0.15f	/* 轴距/2 */
#define CHASSIS_B	0.15f	/* 轮距/2 */

typedef struct {
    // 转子转速
    float rotorSpeed[4];
    // 转矩
    float rotorTorgue[4];

    float   vx;
    float   vy;
    float   vw;
    
	  float   realvx;
    float   realvy;
    float   realvw;
    
	  float   Fx;
    float   Fy;
    float   T;
    
} ChassisData_TYPE;

extern volatile ChassisData_TYPE ChassisDATA;

void Chassis_INIT( ChassisData_TYPE *cd);
void Chassis_UPDATE( ChassisData_TYPE *cd, float vx, float vy, float vw);
void Chassis_Solve_Speed( ChassisData_TYPE *cd, float *v);

#endif

#include "Chassis.h"
#include "math.h"

volatile ChassisData_TYPE ChassisDATA;

void Chassis_INIT( ChassisData_TYPE *cd) {
    cd->vx                 = 0;
    cd->vy                 = 0;
    cd->vw                 = 0;
    
}

void Chassis_UPDATE( ChassisData_TYPE *cd, float vx, float vy, float vw) {
    cd->vx = vx;
    cd->vy = vy;
    cd->vw = vw;
}


void Chassis_Solve_Speed( ChassisData_TYPE *cd, float *v)
{
	const float k = CHASSIS_A + CHASSIS_B;

	v[0] = cd->vx - cd->vy - k * (cd->vw);	 // LT
	v[1] = cd->vx + cd->vy - k * (cd->vw);	 // LB
	v[2] = -(cd->vx - cd->vy + k * (cd->vw));	 // RB
  v[3] = -(cd->vx + cd->vy + k * (cd->vw));	 // RT
}

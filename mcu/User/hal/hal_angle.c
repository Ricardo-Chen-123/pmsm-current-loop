#include "hal_angle.h"
#include "bsp_encoder.h"

void HalAngle_Init(void)
{
    BspEncoder_Init();
}

bool HalAngle_Read(float *mech_rad, float *speed_rad_s)
{
    return (BspEncoder_Read(mech_rad, speed_rad_s) != 0u);
}

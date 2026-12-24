#include "hal_pwm.h"
#include "bsp_pwm.h"

void HalPwm_Init(void)
{
    BspPwm_Init();
}

void HalPwm_SetDuty(float da, float db, float dc)
{
    BspPwm_SetDuty(da, db, dc);
}

void HalPwm_Enable(bool en)
{
    BspPwm_Enable(en);
}

bool HalPwm_IsEnabled(void)
{
    return BspPwm_IsEnabled();
}

#include "bsp_pwm.h"

static float s_duty[3] = {0.5f, 0.5f, 0.5f};
static bool s_enabled = false;

static float bsp_pwm_clamp01(float x)
{
    if (x < 0.0f)
    {
        return 0.0f;
    }
    if (x > 1.0f)
    {
        return 1.0f;
    }
    return x;
}

void BspPwm_Init(void)
{
    /* TODO(P2): 开 TIM1 时钟、配置三相通道为互补 PWM 中心对齐、死区、初始占空比 50%；
     * 配置更新中断为控制节拍；同时把三相上下桥臂先置为关断安全态。 */
    s_duty[0] = 0.5f;
    s_duty[1] = 0.5f;
    s_duty[2] = 0.5f;
    s_enabled = false;
}

void BspPwm_SetDuty(float da, float db, float dc)
{
    s_duty[0] = bsp_pwm_clamp01(da);
    s_duty[1] = bsp_pwm_clamp01(db);
    s_duty[2] = bsp_pwm_clamp01(dc);
    /* TODO(P2): 转换成 CCR 比较值写入 TIM1->CCR1/2/3（预装载，更新事件统一生效） */
}

void BspPwm_Enable(bool en)
{
    s_enabled = en;
    /* TODO(P2): en=1 置 MOE / 使能输出；en=0 立即关闭 MOE（或触发刹车），上下桥臂全关 */
}

bool BspPwm_IsEnabled(void)
{
    return s_enabled;
}

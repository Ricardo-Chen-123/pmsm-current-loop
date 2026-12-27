#include "bsp_pwm.h"

#include "tim.h"            /* CubeMX 生成：extern TIM_HandleTypeDef htim1; */
#include "stm32f4xx_hal.h"
#include "board_config.h"

/*
 * TIM1 PWM 驱动（A 板 CubeMX 版）：
 *   - 时基/通道/GPIO 初始化全部由 CubeMX MX_TIM1_Init()（tim.c）完成：
 *       中心对齐 1、ARR=8999、RCR=1、PSC=0（PWM 10 kHz）、PWM1、初始 Pulse=4500、
 *       CCR 预装载开、OSSR/OSSI 使能、BRK 关闭、OCPolarity=High
 *   - 引脚为 A 板电调口单端输出：CH1=PA8、CH2=PA9、CH3=PE13（CHxN 下桥 A 板未引出）
 *   - 为什么不在这里调 HAL_TIM_PWM_Start：
 *       HAL_TIM_PWM_Start 会顺带置位 MOE（__HAL_TIM_MOE_ENABLE）和 CEN，
 *       导致上电初始化瞬间就开始输出 PWM！这里只手动置 CCER 的 CCxE，并保持 CEN=0、MOE=0，
 *       真正开输出由 BspPwm_Enable(true) 控制。
 *   - 热路径（BspPwm_SetDuty / BspPwm_Enable）保持寄存器直写，供后续 10 kHz 电流环 ISR 使用
 *   - 更新中断 TIM1_UP_TIM10_IRQn 与 BKIN 硬件刹车尚未打开，接电流环时在 P3 补
 */

static float s_duty[3] = { 0.5f, 0.5f, 0.5f };
static bool  s_enabled = false;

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

/* 占空比 0..1 -> CCR 比较值（中心对齐下 duty = CCR / (ARR+1)） */
static uint16_t bsp_pwm_duty_to_ccr(float duty)
{
    float ccr = bsp_pwm_clamp01(duty) * (float)(BOARD_TIM1_ARR + 1UL);
    if (ccr > (float)BOARD_TIM1_ARR)
    {
        ccr = (float)BOARD_TIM1_ARR;
    }
    return (uint16_t)(ccr + 0.5f);
}

/* 热路径：只写预装载比较寄存器，等下一个更新事件生效 */
static void bsp_pwm_write_ccr(float da, float db, float dc)
{
    TIM1->CCR1 = (uint32_t)bsp_pwm_duty_to_ccr(da);
    TIM1->CCR2 = (uint32_t)bsp_pwm_duty_to_ccr(db);
    TIM1->CCR3 = (uint32_t)bsp_pwm_duty_to_ccr(dc);
}

void BspPwm_Init(void)
{
    /* MX_TIM1_Init() 已在 CubeMX main() 中执行，此处不重复初始化定时器/时钟/GPIO */

    /* 只打开三路单端通道输出使能 CCxE；MOE=0 时引脚被 OSSI/OSSR 强制为无效电平（低） */
    TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
    TIM1->CCER &= ~(TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE);

    /* 先产生一次更新事件把预装载值刷进影子寄存器，再确保计数器与 MOE 关闭 */
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->BDTR &= ~TIM_BDTR_MOE;

    s_duty[0] = 0.5f;
    s_duty[1] = 0.5f;
    s_duty[2] = 0.5f;
    s_enabled = false;

    /* TODO(P2)：上板用示波器核对 PA8/PA9/PE13 波形、相位与 UEV 频率（10 kHz vs 5 kHz，RCR 验证） */
}

void BspPwm_SetDuty(float da, float db, float dc)
{
    s_duty[0] = bsp_pwm_clamp01(da);
    s_duty[1] = bsp_pwm_clamp01(db);
    s_duty[2] = bsp_pwm_clamp01(dc);

    bsp_pwm_write_ccr(s_duty[0], s_duty[1], s_duty[2]);
}

void BspPwm_Enable(bool en)
{
    if (en)
    {
        if (!s_enabled)
        {
            /* 使能前先把当前占空比刷新进影子寄存器，并从计数器 0 开始输出 */
            bsp_pwm_write_ccr(s_duty[0], s_duty[1], s_duty[2]);
            TIM1->EGR = TIM_EGR_UG;
            TIM1->CR1 |= TIM_CR1_CEN;
            TIM1->BDTR |= TIM_BDTR_MOE;
            s_enabled = true;
        }
    }
    else
    {
        /* 先撤 MOE 关输出，再停计数器；OSSR/OSSI 保证撤 MOE 后引脚为无效电平 */
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        TIM1->CR1 &= ~TIM_CR1_CEN;
        s_enabled = false;
    }
}

bool BspPwm_IsEnabled(void)
{
    return s_enabled;
}

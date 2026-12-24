#include "bsp_pwm.h"

#include "board_config.h"
#include "stm32f4xx.h"

/*
 * TIM1 三相互补 PWM（P2 驱动草案）：
 *   - 中心对齐 1 模式，PWM 频率 = SYSTEM / (2*(ARR+1)) = CTRL_FREQ_HZ（10 kHz）
 *   - 三路互补输出 CH1/CH1N/CH2/CH2N/CH3/CH3N，带死区
 *   - 占空比写 CCR 预装载，下个更新事件统一生效，不会在周期中间撕裂
 *   - 关断只动 MOE（主输出使能）；OSSR/OSSI 使能，MOE=0 时引脚强制无效电平
 *   - 当前未打开更新中断，也未接 BKIN 硬件刹车、未做 OR 保护：留给 P3 接电流环时补
 *
 * 注意：这是按默认引脚与死区写的草案，第一次上板务必先不接电机/低压限流，
 *       用示波器核对上下桥互补波形、死区宽度与更新事件频率后再带电机。
 */

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       source;
    uint8_t       af;
} BspPwmPin_t;

static const BspPwmPin_t s_pwm_pins[6] =
{
    BOARD_PWM_CH1_PIN_DEF,
    BOARD_PWM_CH1N_PIN_DEF,
    BOARD_PWM_CH2_PIN_DEF,
    BOARD_PWM_CH2N_PIN_DEF,
    BOARD_PWM_CH3_PIN_DEF,
    BOARD_PWM_CH3N_PIN_DEF
};

static float s_duty[3] = { 0.5f, 0.5f, 0.5f };
static bool  s_enabled  = false;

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

/* 占空比 0..1 -> CCR 比较值（中心对齐下 duty = CCR / ARR） */
static uint16_t bsp_pwm_duty_to_ccr(float duty)
{
    float ccr = bsp_pwm_clamp01(duty) * (float)(BOARD_TIM1_ARR + 1UL);
    if (ccr > (float)BOARD_TIM1_ARR)
    {
        ccr = (float)BOARD_TIM1_ARR;
    }
    return (uint16_t)(ccr + 0.5f);
}

static void bsp_pwm_write_ccr(float da, float db, float dc)
{
    TIM_SetCompare1(TIM1, (uint32_t)bsp_pwm_duty_to_ccr(da));
    TIM_SetCompare2(TIM1, (uint32_t)bsp_pwm_duty_to_ccr(db));
    TIM_SetCompare3(TIM1, (uint32_t)bsp_pwm_duty_to_ccr(dc));
}

void BspPwm_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct;
    TIM_OCInitTypeDef TIM_OCInitStruct;
    TIM_BDTRInitTypeDef TIM_BDTRInitStruct;
    uint32_t i;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    /* 1. 六路引脚：复用推挽；下拉使能前栅极输入不悬空 */
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_High_Speed;
    GPIO_InitStruct.GPIO_PuPd  = GPIO_PuPd_DOWN;
    for (i = 0u; i < (uint32_t)(sizeof(s_pwm_pins) / sizeof(s_pwm_pins[0])); i++)
    {
        GPIO_InitStruct.GPIO_Pin = s_pwm_pins[i].pin;
        GPIO_Init(s_pwm_pins[i].port, &GPIO_InitStruct);
        GPIO_PinAFConfig(s_pwm_pins[i].port, s_pwm_pins[i].source, s_pwm_pins[i].af);
    }

    /* 2. 时基：中心对齐，Tclk=180 MHz、ARR=8999 -> PWM 10 kHz。
     *    RCR=1：中心对齐下溢出与下溢各产生一次更新事件，重复计数取 1 可让
     *    更新事件每个完整 PWM 周期只发生一次（10 kHz 控制节拍）。
     *    TODO(上板核对)：接中断前翻转 GPIO 实测 UEV 频率，若为 5 kHz/20 kHz 则调 RCR。 */
    TIM_TimeBaseStructInit(&TIM_TimeBaseStruct);
    TIM_TimeBaseStruct.TIM_Prescaler         = 0u;
    TIM_TimeBaseStruct.TIM_CounterMode       = TIM_CounterMode_CenterAligned1;
    TIM_TimeBaseStruct.TIM_Period            = (uint16_t)BOARD_TIM1_ARR;
    TIM_TimeBaseStruct.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseStruct.TIM_RepetitionCounter = 1u;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStruct);

    /* 3. 三通道：PWM1 模式，上下桥都输出，空闲态复位 */
    TIM_OCStructInit(&TIM_OCInitStruct);
    TIM_OCInitStruct.TIM_OCMode       = TIM_OCMode_PWM1;
    TIM_OCInitStruct.TIM_OutputState  = TIM_OutputState_Enable;
    TIM_OCInitStruct.TIM_OutputNState = TIM_OutputNState_Enable;
    TIM_OCInitStruct.TIM_Pulse        = (uint32_t)bsp_pwm_duty_to_ccr(0.5f);
    TIM_OCInitStruct.TIM_OCPolarity   = TIM_OCPolarity_High;
    TIM_OCInitStruct.TIM_OCNPolarity  = TIM_OCNPolarity_High;
    TIM_OCInitStruct.TIM_OCIdleState  = TIM_OCIdleState_Reset;
    TIM_OCInitStruct.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &TIM_OCInitStruct);
    TIM_OC2Init(TIM1, &TIM_OCInitStruct);
    TIM_OC3Init(TIM1, &TIM_OCInitStruct);

    /* 4. CCR 预装载：新占空比在更新事件统一生效 */
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);

    /* 5. 刹车与死区：死区 500 ns；自动输出关（MOE 只由 BspPwm_Enable 控制）；
     *    OSSR/OSSI 使能：MOE=0 时六路输出强制无效电平，不随定时器翻转。
     *    TODO(P3)：把硬件过流比较器接到 BKIN 并打开 Break。 */
    TIM_BDTRStructInit(&TIM_BDTRInitStruct);
    TIM_BDTRInitStruct.TIM_OSSRState       = TIM_OSSRState_Enable;
    TIM_BDTRInitStruct.TIM_OSSIState       = TIM_OSSIState_Enable;
    TIM_BDTRInitStruct.TIM_LOCKLevel       = TIM_LOCKLevel_OFF;
    TIM_BDTRInitStruct.TIM_DeadTime        = (uint8_t)BOARD_PWM_DEADTIME_TICKS;
    TIM_BDTRInitStruct.TIM_Break           = TIM_Break_Disable;
    TIM_BDTRInitStruct.TIM_BreakPolarity   = TIM_BreakPolarity_High;
    TIM_BDTRInitStruct.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
    TIM_BDTRConfig(TIM1, &TIM_BDTRInitStruct);

    /* 6. 先产生一次更新事件把预装载值刷进影子寄存器，再保持关断 */
    TIM_GenerateEvent(TIM1, TIM_EventSource_Update);

    s_duty[0] = 0.5f;
    s_duty[1] = 0.5f;
    s_duty[2] = 0.5f;
    s_enabled = false;

    TIM_Cmd(TIM1, DISABLE);
    TIM_CtrlPWMOutputs(TIM1, DISABLE);

    /* TODO(P2/P3)：使能 TIM1_UP_TIM10_IRQn（优先级 BOARD_IRQ_PRIO_PWM）并在此文件实现
     * TIM1_UP_TIM10_IRQHandler：采样 -> FocCtrl_Run -> BspPwm_SetDuty -> 快照/保护。 */
}

void BspPwm_SetDuty(float da, float db, float dc)
{
    s_duty[0] = bsp_pwm_clamp01(da);
    s_duty[1] = bsp_pwm_clamp01(db);
    s_duty[2] = bsp_pwm_clamp01(dc);

    /* 写入的是预装载寄存器，硬件在下一个更新事件统一搬到有效寄存器 */
    bsp_pwm_write_ccr(s_duty[0], s_duty[1], s_duty[2]);
}

void BspPwm_Enable(bool en)
{
    if (en)
    {
        if (!s_enabled)
        {
            /* 使能前先把当前占空比刷新进影子寄存器，并确保从计数器 0 开始输出 */
            bsp_pwm_write_ccr(s_duty[0], s_duty[1], s_duty[2]);
            TIM_GenerateEvent(TIM1, TIM_EventSource_Update);
            TIM_Cmd(TIM1, ENABLE);
            TIM_CtrlPWMOutputs(TIM1, ENABLE);   /* MOE=1 */
            s_enabled = true;
        }
    }
    else
    {
        /* 先撤 MOE 关六路输出，再停计数器；OSSR/OSSI 保证撤 MOE 后引脚为无效电平 */
        TIM_CtrlPWMOutputs(TIM1, DISABLE);
        TIM_Cmd(TIM1, DISABLE);
        s_enabled = false;
    }
}

bool BspPwm_IsEnabled(void)
{
    return s_enabled;
}

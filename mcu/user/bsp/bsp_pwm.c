#include "bsp_pwm.h"

#include "stm32f4xx_hal.h"
#include "board_config.h"

/*
 * TIM1 三相互补 PWM（HAL 初始化 + 寄存器热路径）：
 *   - 初始化走 HAL（HAL_TIM_PWM_Init / HAL_TIM_PWM_ConfigChannel /
 *     HAL_TIMEx_ConfigBreakDeadTime），GPIO/时钟在 HAL_TIM_PWM_MspInit()
 *   - 占空比写入与 MOE/计数器开关保留寄存器直写，供后续 10 kHz 电流环 ISR 使用
 *   - 中心对齐 1 模式，PWM 频率 = SYSTEM / (2*(ARR+1)) = CTRL_FREQ_HZ（10 kHz）
 *   - 三路互补输出 CH1/CH1N/CH2/CH2N/CH3/CH3N，死区 500 ns
 *   - 占空比写 CCR 预装载，下个更新事件统一生效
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

static TIM_HandleTypeDef s_htim1;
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

/* 热路径：只写预装载比较寄存器，等下一个更新事件生效 */
static void bsp_pwm_write_ccr(float da, float db, float dc)
{
    TIM1->CCR1 = (uint32_t)bsp_pwm_duty_to_ccr(da);
    TIM1->CCR2 = (uint32_t)bsp_pwm_duty_to_ccr(db);
    TIM1->CCR3 = (uint32_t)bsp_pwm_duty_to_ccr(dc);
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t i;

    if (htim->Instance != TIM1)
    {
        return;
    }

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();

    /* 六路引脚：复用推挽；下拉使能前栅极输入不悬空 */
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    for (i = 0u; i < (uint32_t)(sizeof(s_pwm_pins) / sizeof(s_pwm_pins[0])); i++)
    {
        gpio.Pin = s_pwm_pins[i].pin;
        gpio.Alternate = s_pwm_pins[i].af;
        HAL_GPIO_Init(s_pwm_pins[i].port, &gpio);
    }
}

void BspPwm_Init(void)
{
    TIM_OC_InitTypeDef oc = {0};
    TIM_BreakDeadTimeConfigTypeDef bdtr = {0};

    /* 1. 时基：中心对齐，Tclk=180 MHz、ARR=8999 -> PWM 10 kHz。
     *    RCR=1：中心对齐下溢出与下溢各产生一次更新事件，重复计数取 1 可让
     *    更新事件每个完整 PWM 周期只发生一次（10 kHz 控制节拍）。
     *    TODO(上板核对)：接中断前翻转 GPIO 实测 UEV 频率，若为 5 kHz/20 kHz 则调 RCR。 */
    s_htim1.Instance = TIM1;
    s_htim1.Init.Prescaler = 0U;
    s_htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
    s_htim1.Init.Period = (uint32_t)BOARD_TIM1_ARR;
    s_htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_htim1.Init.RepetitionCounter = 1U;
    s_htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    (void)HAL_TIM_PWM_Init(&s_htim1);

    /* 2. 三通道：PWM1 模式，上下桥都输出，空闲态复位；CCR 预装载 */
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = (uint32_t)bsp_pwm_duty_to_ccr(0.5f);
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_3);

    /* HAL_TIM_PWM_ConfigChannel 只写 CCMR/CCR，不置 CCxE/CCxNE。这里按原 SPL 行为
     * 先打开六路通道输出使能，MOE 仍由 BDTR 保持 0，真正输出由 BspPwm_Enable 控制 */
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE
                | TIM_CCER_CC2E | TIM_CCER_CC2NE
                | TIM_CCER_CC3E | TIM_CCER_CC3NE;

    /* 3. 刹车与死区：死区 500 ns；自动输出关（MOE 只由 BspPwm_Enable 控制）；
     *    OSSR/OSSI 使能：MOE=0 时六路输出强制无效电平，不随定时器翻转。
     *    TODO(P3)：把硬件过流比较器接到 BKIN 并打开 Break。 */
    bdtr.OffStateRunMode = TIM_OSSR_ENABLE;
    bdtr.OffStateIDLEMode = TIM_OSSI_ENABLE;
    bdtr.LockLevel = TIM_LOCKLEVEL_OFF;
    bdtr.DeadTime = (uint32_t)BOARD_PWM_DEADTIME_TICKS;
    bdtr.BreakState = TIM_BREAK_DISABLE;
    bdtr.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    bdtr.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    (void)HAL_TIMEx_ConfigBreakDeadTime(&s_htim1, &bdtr);

    /* 4. 先产生一次更新事件把预装载值刷进影子寄存器，再保持计数器与 MOE 关闭 */
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->BDTR &= ~TIM_BDTR_MOE;

    s_duty[0] = 0.5f;
    s_duty[1] = 0.5f;
    s_duty[2] = 0.5f;
    s_enabled = false;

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
            TIM1->EGR = TIM_EGR_UG;
            TIM1->CR1 |= TIM_CR1_CEN;
            TIM1->BDTR |= TIM_BDTR_MOE;        /* MOE=1 */
            s_enabled = true;
        }
    }
    else
    {
        /* 先撤 MOE 关六路输出，再停计数器；OSSR/OSSI 保证撤 MOE 后引脚为无效电平 */
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        TIM1->CR1 &= ~TIM_CR1_CEN;
        s_enabled = false;
    }
}

bool BspPwm_IsEnabled(void)
{
    return s_enabled;
}

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/*
 * 板级固定配置：与具体硬件绑定，改这里不需要动算法层。
 * 单位一律用 SI（Hz / s / V / A / rad），变量名带单位后缀。
 */

#define BOARD_HSE_HZ            12000000UL
#define BOARD_SYSCLK_HZ         180000000UL   /* F427: HSE 12M / M=12 * N=360 / P=2 = 180 MHz */

/* 电流环控制节拍（TIM1 更新中断）与后台节拍（SysTick） */
#define CTRL_FREQ_HZ            10000U
#define CTRL_TS_S               (1.0f / (float)CTRL_FREQ_HZ)
#define TICK_FREQ_HZ            1000U

/* 驱动板参数（P2 接入 TIM1/ADC 时按实际硬件核对） */
#define BOARD_VBUS_NOMINAL_V    24.0f
#define BOARD_PWM_DEADTIME_NS   500U          /* 死区占位值，按驱动板/预驱确认 */

/* ---- TIM1 三相互补 PWM（P2 草案，引脚按常见 F427 封装分配，投板前核对原理图） ---- */
/* 每项顺序：{端口, 引脚, 引脚源, 复用功能}；换板只改这里 */
#define BOARD_PWM_CH1_PIN_DEF   { GPIOA, GPIO_Pin_8,  GPIO_PinSource8,  GPIO_AF_TIM1 }   /* U 上桥 */
#define BOARD_PWM_CH1N_PIN_DEF  { GPIOA, GPIO_Pin_7,  GPIO_PinSource7,  GPIO_AF_TIM1 }   /* U 下桥 */
#define BOARD_PWM_CH2_PIN_DEF   { GPIOA, GPIO_Pin_9,  GPIO_PinSource9,  GPIO_AF_TIM1 }   /* V 上桥 */
#define BOARD_PWM_CH2N_PIN_DEF  { GPIOB, GPIO_Pin_0,  GPIO_PinSource0,  GPIO_AF_TIM1 }   /* V 下桥 */
#define BOARD_PWM_CH3_PIN_DEF   { GPIOA, GPIO_Pin_10, GPIO_PinSource10, GPIO_AF_TIM1 }   /* W 上桥 */
#define BOARD_PWM_CH3N_PIN_DEF  { GPIOB, GPIO_Pin_1,  GPIO_PinSource1,  GPIO_AF_TIM1 }   /* W 下桥 */

/* 中心对齐：PWM 频率 = f_timer / (2 * (ARR + 1)) = CTRL_FREQ_HZ */
#define BOARD_TIM1_ARR          ((BOARD_SYSCLK_HZ / (2UL * CTRL_FREQ_HZ)) - 1UL)

/* 死区计数：DTG 线性段 0..127 时 DT = DTG * tDTS（tDTS = 1 / f_timer）；
 * 500 ns * 180 MHz = 90，落在 127 以内。超出 127 需换 DTG 的非线性编码段。 */
#define BOARD_PWM_DEADTIME_TICKS  (((BOARD_SYSCLK_HZ / 1000000UL) * BOARD_PWM_DEADTIME_NS) / 1000UL)

/* 中断优先级（数值越小越高；分组见 BspTick/P2 初始化约定） */
#define BOARD_IRQ_PRIO_PWM      0U    /* TIM1 更新中断：电流环最高 */
#define BOARD_IRQ_PRIO_TICK     1U    /* SysTick 1 ms */
#define BOARD_IRQ_PRIO_CAN      2U    /* CAN RX */

#endif

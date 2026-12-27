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

/* ---- TIM1 PWM 引脚（已按 RoboMaster 开发板 A 型原理图核实） ----
 * A 板电调排针只引出 TIM1 的 3 路上桥单端 PWM：CH1=PA8、CH2=PA9、CH3=PE13（注意 CH3 不在默认 PA10）。
 * 下桥 CHxN 未在电调口引出；默认占位脚在 A 板上另有用途（PA7=OLED、PA10=USB_FS_ID、PB0/1=ADC 扩展），严禁使用。
 * 注：GPIO/AF 初始化现在由 CubeMX .ioc 生成的 tim.c 负责，下列宏作为板级定义记录与后续扩展参考，
 *     若改引脚必须同步在 CubeMX .ioc 里改 Pinout。 */
#define BOARD_PWM_CH1_PIN_DEF   { GPIOA, GPIO_PIN_8,  GPIO_AF1_TIM1 }   /* U 相（电调口 CH1，单端） */
#define BOARD_PWM_CH2_PIN_DEF   { GPIOA, GPIO_PIN_9,  GPIO_AF1_TIM1 }   /* V 相（电调口 CH2，单端） */
#define BOARD_PWM_CH3_PIN_DEF   { GPIOE, GPIO_PIN_13, GPIO_AF1_TIM1 }   /* W 相（电调口 CH3，单端，PE13） */

/* 中心对齐：PWM 频率 = f_timer / (2 * (ARR + 1)) = CTRL_FREQ_HZ */
#define BOARD_TIM1_ARR          ((BOARD_SYSCLK_HZ / (2UL * CTRL_FREQ_HZ)) - 1UL)

/* 死区计数：DTG 线性段 0..127 时 DT = DTG * tDTS（tDTS = 1 / f_timer）；
 * 500 ns * 180 MHz = 90，落在 127 以内。超出 127 需换 DTG 的非线性编码段。 */
#define BOARD_PWM_DEADTIME_TICKS  (((BOARD_SYSCLK_HZ / 1000000UL) * BOARD_PWM_DEADTIME_NS) / 1000UL)

/* 中断优先级（数值越小越高；HAL NVIC 分组 4：4 位抢占、0 位子优先级） */
#define BOARD_IRQ_PRIO_PWM      0U    /* TIM1 更新中断：电流环最高 */
#define BOARD_IRQ_PRIO_TICK     1U    /* SysTick 1 ms */
#define BOARD_IRQ_PRIO_CAN      2U    /* CAN RX */
#define BOARD_IRQ_PRIO_UART     3U    /* USART2 RX/TX 中断：调试与上位机协议，低于 PWM/Tick/CAN */

#endif

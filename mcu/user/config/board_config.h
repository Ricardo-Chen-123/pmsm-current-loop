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

#endif

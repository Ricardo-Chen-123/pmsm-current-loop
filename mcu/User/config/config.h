#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>

#include "board_config.h"
#include "motor_config.h"
#include "ctrl_config.h"

/*
 * 运行时控制参数（纯数据，不含硬件依赖，可在 PC 上编译）。
 * 后台通过 SrvParam_Update() 整体校验并切换，控制中断只读当前生效的一份。
 * 单位：A / V / Ohm / H / Wb / rad；电流环周期由 CTRL_TS_S 给出。
 */
typedef struct
{
    /* 参数版本号：由 SrvParam_Update() 每次成功提交后自增（0 = 初始默认值）。
     * 控制中断在周期开始处比较该号，变化时重装 PI 增益，实现“下周期生效”。 */
    uint32_t revision;

    /* 电机本体参数 */
    float pole_pairs;
    float rs_ohm;
    float ld_h;
    float lq_h;
    float flux_wb;

    /* d/q 轴电流环 PI（位置式 + 反算抗饱和） */
    float kp_d;
    float ki_d;
    float kaw_d;
    float kp_q;
    float ki_q;
    float kaw_q;

    /* 限值与保护 */
    float i_limit_a;        /* d/q 电流给定限幅（A） */
    float overcurrent_a;    /* 软件过流保护阈值（A，峰值） */
    float v_util;           /* 电压利用率 0~1，圆限幅 v_max = v_util * vbus / sqrt(3) */
    float theta_offset_rad; /* 电角度零位偏置（rad） */
    float vbus_min_v;       /* 母线欠压阈值（V） */
    float vbus_max_v;       /* 母线过压阈值（V） */
} CtlParams_t;

/* 用 config 头文件里的默认宏填充一份完整的参数 */
void Cfg_LoadDefaults(CtlParams_t *p);

/* 参数合法性校验（范围 + NaN 检查），不通过返回 false */
bool Cfg_Validate(const CtlParams_t *p);

#endif

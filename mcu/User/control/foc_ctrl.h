#ifndef FOC_CTRL_H
#define FOC_CTRL_H

#include <stdint.h>

#include "config.h"
#include "foc_math.h"
#include "pi.h"

/*
 * 单电机 PMSM 电流环控制核心（纯计算，不直接访问外设）。
 * 调用顺序：采样 -> Foc_Clarke -> Foc_Park -> d/q PI -> 电压圆限幅
 *           -> Foc_InvPark -> Foc_Svpwm -> 占空比。
 * 时间关键的调用方式：TIM1 更新中断中每次 CTRL_TS_S 调一次 FocCtrl_Run()。
 */

typedef struct
{
    float ia;
    float ib;
    float ic;
    float theta_mech_rad;   /* 机械角（rad） */
    float vbus_v;           /* 母线电压（V） */
    float id_ref_a;         /* d 轴电流给定（A） */
    float iq_ref_a;         /* q 轴电流给定（A） */
    uint8_t enable;         /* 0：关断输出并清 PI；1：闭环运行 */
} FocInput_t;

typedef struct
{
    float duty[3];          /* 三相上桥臂占空比 0..1 */
    float id_a;
    float iq_a;
    float id_ref_a;
    float iq_ref_a;
    float vd_v;             /* 圆限幅后的 dq 电压 */
    float vq_v;
    float theta_elec_rad;
    float v_limit_v;
    uint8_t enabled;
} FocOutput_t;

typedef struct
{
    PiCtrl_t pi_d;
    PiCtrl_t pi_q;
    uint32_t applied_revision;   /* 已装入 PI 的 cfg->revision，用于检测在线改参 */
} FocCtrl_t;

/* 用配置初始化 PI 与限幅（会清零积分器） */
void FocCtrl_Init(FocCtrl_t *c, const CtlParams_t *cfg);

/* 清积分器（保持参数） */
void FocCtrl_Reset(FocCtrl_t *c);

/*
 * 执行一次电流环计算；参数取当前生效的 cfg（双缓冲只读指针）。
 * 若 cfg->revision 与上次装入的不同，会先在该周期开头重装 d/q 增益（保留积分器），
 * 因此在线改参总是在控制周期边界整体生效，不会出现 kp 已换、ki 未换的半更新状态。
 */
void FocCtrl_Run(FocCtrl_t *c, const CtlParams_t *cfg, const FocInput_t *in, FocOutput_t *out);

#endif

#ifndef FOC_CTRL_H
#define FOC_CTRL_H

#include <stdint.h>

#include "config.h"
#include "foc_math.h"
#include "pi.h"

/*
 * PMSM 电流环控制核心（纯计算，不直接访问 MCU 外设，可在 PC 单测）。
 * 当前实现：纯 PI 电压（未加解耦前馈 v_ff=0）+ dq 电压圆限幅 + 单次精确反算抗饱和。
 *
 * P1 中断与恢复语义：
 * - in.bridge_mode 描述功率桥实际拓扑状态，由底层根据 BKIN(MOE)/COAST/OIS 配置判定后填入：
 *     FOC_BRIDGE_NORMAL : 正常 SVPWM，桥端平均电压由占空比决定
 *     FOC_BRIDGE_HIZ    : 六管全关 Hi-Z（COAST 或 OISx=OISxN=0 的 Break），走体二极管续流
 *     FOC_BRIDGE_LS_ON  : 三低边沟道导通（OISx=0,OISxN=1，注意属 ASC 制动，限低速低能短窗口）
 * - 中断期间 out->duty / out->vd_v / out->vq_v 仍是控制器计算出的指令值（v_PI*），
 *   不代表电机端实际电压 v_bridge；功率级是否真正输出取决于硬件 MOE 与驱动器状态。
 * - 观测器默认仅作监测/对照，不接管正常闭环反馈（P1 §4.2 定位纪律）。
 */

typedef enum
{
    FOC_BRIDGE_NORMAL = 0,
    FOC_BRIDGE_HIZ    = 1,
    FOC_BRIDGE_LS_ON  = 2
} FocBridgeMode_t;

typedef enum
{
    FOC_REC_A_CONTINUOUS = 0,  /* A：中断期间不冻结，PI 照常积分 */
    FOC_REC_B_FREEZE     = 1,  /* B：中断期间冻结积分器，恢复后照常积分 */
    FOC_REC_C_REF_RAMP   = 2,  /* C：中断期冻结 + 恢复后 iq* 从恢复时刻反馈值斜坡跟踪目标 */
    FOC_REC_D_BUMPLESS   = 3   /* D：中断期冻结 + 恢复瞬间解析积分器预置（含圆限幅投影） */
} FocRecStrategy_t;

typedef struct
{
    float ia;
    float ib;
    float ic;
    float theta_mech_rad;   /* 机械角（rad） */
    float vbus_v;           /* 母线电压（V） */
    float id_ref_a;         /* d 轴电流给定（A） */
    float iq_ref_a;         /* q 轴电流目标给定（A） */
    uint8_t enable;         /* 0：关断输出并清 PI；1：闭环运行 */
    uint8_t bridge_mode;    /* FocBridgeMode_t：正常 / Hi-Z / 三低边导通 */
    float omega_e_rad_s;    /* 实时电角速度（rad/s，编码器测得，供观测器交叉耦合项） */
} FocInput_t;

typedef struct
{
    float duty[3];          /* 控制器输出的三相上桥臂占空比 0..1（中断期桥端不由此决定） */
    float id_a;             /* ADC 重构口径 dq 电流（未切换观测器时 PI 反馈同此） */
    float iq_a;
    float id_ref_a;
    float iq_ref_a;         /* 实际送入 PI 的 q 轴给定（策略 C 斜坡时为斜坡值） */
    float vd_v;             /* 圆限幅后的 dq 电压指令 */
    float vq_v;
    float theta_elec_rad;
    float v_limit_v;        /* 本拍圆限幅上限 v_util*vbus/sqrt(3) */
    uint8_t enabled;
    uint8_t bridge_mode;    /* 本拍桥模式回显（供遥测/快照记录） */
    float obs_id_a;         /* 拓扑感知开环电流观测器输出 */
    float obs_iq_a;
    float obs_bound_a;      /* 当前中断时长下 d/q 误差上界较大者（简化范数预算） */
} FocOutput_t;

typedef struct
{
    PiCtrl_t pi_d;
    PiCtrl_t pi_q;
    uint32_t applied_revision;   /* 已装入 PI 的 cfg->revision，用于检测在线改参 */

    /* ---- P1 恢复策略状态 ---- */
    FocRecStrategy_t strategy;
    float ramp_rate_a_per_s;     /* 策略 C 参考斜坡速率（A/s，>0，默认 100 A/s 预研假设） */
    float iq_ramp_a;             /* 策略 C 当前斜坡给定 */
    uint8_t ramp_active;
    uint8_t was_interrupted;     /* 上一拍是否处于中断态（用于检测恢复沿） */
    float vd_hold_v;             /* 中断前最后一个正常有效电压矢量（策略 D 的 v_target） */
    float vq_hold_v;

    /* ---- P1 拓扑感知电流观测器参数与状态（Rs/Ld/Lq/ψf 取 CtlParams_t） ---- */
    uint8_t obs_feedback_for_recovery; /* 1 = 策略 D 恢复沿的 e+ 采用观测器电流（默认 0 用 ADC） */
    float diode_vf_v;            /* 体二极管正向压降 V_F（默认 0.8 V） */
    float r_leg_ohm;             /* 低边沟道导通回路电阻 R_DS(on)+R_sh（默认 12 mΩ） */
    float obs_d_v;               /* d 轴集总输入误差幅值界 D_d（V），用于误差上界 */
    float obs_q_v;               /* q 轴集总输入误差幅值界 D_q（V），并入角差/磁链/参数误差 */
    float obs_id;                /* 观测器 dq 电流状态 */
    float obs_iq;
    float obs_elapsed_s;         /* 本次中断已持续时间（s） */
} FocCtrl_t;

/* 用配置初始化 PI 与限幅（会清零积分器；恢复策略默认 A 基线，观测器默认不接管反馈） */
void FocCtrl_Init(FocCtrl_t *c, const CtlParams_t *cfg);

/* 清积分器与恢复/观测器暂态状态（保持参数与策略选择） */
void FocCtrl_Reset(FocCtrl_t *c);

/* 配置恢复策略 A/B/C/D 与策略 C 斜坡速率；obs_use_for_recovery=0 时策略 D 用 ADC 反馈求 e+ */
void FocCtrl_SetRecovery(FocCtrl_t *c, FocRecStrategy_t strategy,
                         float iq_ramp_rate_a_per_s, uint8_t obs_use_for_recovery);

/*
 * 简化观测器电流误差上界（P1 §4.2，把交叉耦合/参数误差并入 D）：
 *   |e(t)| <= |e0|*exp(-R*t/L) + (D/R)*(1 - exp(-R*t/L))，R,L<=0 或 t<0 时返回 0
 */
float FocCtrl_ObserverErrorBound(float e0, float D, float rs_ohm, float L_h, float t_s);

/*
 * 执行一次电流环计算；参数取当前生效的 cfg。
 * 若 cfg->revision 与上次装入的不同，先在该周期开头重装 d/q 增益（保留积分器）。
 */
void FocCtrl_Run(FocCtrl_t *c, const CtlParams_t *cfg, const FocInput_t *in, FocOutput_t *out);

#endif

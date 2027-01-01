#ifndef PI_H
#define PI_H

/*
 * 位置式 PI 控制器（带反算抗饱和 back-calculation）。
 *
 * 本模块拆成两步供矢量控制使用：
 *   1) Pi_CalcUnsat() 算出未限幅输出 u_unsat = kp*e + integ（只更新 err，不动积分器）；
 *   2) 外部完成 dq 电压圆限幅得到实际施加的 u_applied 后，调用 Pi_ApplyUpdate()
 *      一次性用最终施加电压做精确反算回代：
 *        integ += dt * (ki * err + kaw * (u_applied - u_unsat))
 * 独立单轴使用也可直接调 Pi_Calc()（内部等价于单轴限幅后调上述两步）。
 */

typedef struct
{
    float kp;
    float ki;
    float kaw;
    float dt;
    float out_limit;
    float integ;
    float out;
    float err;
} PiCtrl_t;

/* out_limit 为对称积分限幅（>0）；dt 为控制周期（s） */
void Pi_Init(PiCtrl_t *pi, float kp, float ki, float kaw, float dt, float out_limit);

/* 清零积分器与输出 */
void Pi_Reset(PiCtrl_t *pi);

/* 在线改参：更新 kp/ki/kaw/dt/out_limit，保留积分器与上次输出状态并压入新限幅 */
void Pi_SetGains(PiCtrl_t *pi, float kp, float ki, float kaw, float dt, float out_limit);

/* 经典 e=0 跟踪预置（integ=output, err=0）；非零误差的无扰预置请用 Pi_PresetForTarget */
void Pi_Track(PiCtrl_t *pi, float output);

/* 计算 u_unsat = kp*e + integ 并保存 err，但不积分、不修改输出 */
float Pi_CalcUnsat(PiCtrl_t *pi, float ref, float fb);

/* 已知本拍未限幅值与实际施加（限幅后）值，做单次精确反算积分更新 */
void Pi_ApplyUpdate(PiCtrl_t *pi, float u_unsat, float u_applied);

/* 只更新输出显示值、不改动积分器（供 B/C/D 中断期冻结积分器时输出遥测） */
void Pi_HoldOutput(PiCtrl_t *pi, float u_out);

/*
 * Bumpless Transfer 积分器预置（策略 D）：
 *   I_pre = v_target - kp*e（调用方若带前馈 v_ff，须先把 v_target 扣除 v_ff 再传入）
 * 注意：只保证电压指令连续，不保证中断期由续流回路决定的实际桥端电压连续。
 */
void Pi_PresetForTarget(PiCtrl_t *pi, float v_target, float ref, float fb);

/* 单轴完整 PI：内部限幅并积分，返回限幅后输出 */
float Pi_Calc(PiCtrl_t *pi, float ref, float fb);

#endif

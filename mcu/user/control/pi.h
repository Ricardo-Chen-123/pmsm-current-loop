#ifndef PI_H
#define PI_H

/*
 * 位置式 PI 控制器（带反算抗饱和 back-calculation）。
 *
 *   e       = ref - fb
 *   u_unsat = kp * e + integ
 *   u       = clamp(u_unsat, -out_limit, +out_limit)
 *   integ  += dt * (ki * e + kaw * (u - u_unsat))
 *   integ   = clamp(integ, -out_limit, +out_limit)
 *
 * 说明：
 * - kaw = 0 时退化为“限幅积分器”，仅在积分器顶到 out_limit 时停止累积；
 * - kaw > 0 时按反算增益把饱和差额拉回积分器（默认 kaw = ki/kp）；
 * - 积分项与输出同量纲（V 或 A），因此积分限幅复用 out_limit。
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

/* out_limit 为对称限幅（>0）；dt 为控制周期（s） */
void Pi_Init(PiCtrl_t *pi, float kp, float ki, float kaw, float dt, float out_limit);

/* 清零积分器与输出 */
void Pi_Reset(PiCtrl_t *pi);

/* 在线改参（无扰）：更新 kp/ki/kaw/dt/out_limit，但保留积分器与上次输出状态，
 * 只把 integral/out 压到新的限幅内。用于运行中改增益，避免积分器被清零造成扰动。 */
void Pi_SetGains(PiCtrl_t *pi, float kp, float ki, float kaw, float dt, float out_limit);

/* 无扰切换：把积分器预置为当前输出，避免切入闭环/切换模式时跳变 */
void Pi_Track(PiCtrl_t *pi, float output);

/* 计算一次并返回限幅后的输出 */
float Pi_Calc(PiCtrl_t *pi, float ref, float fb);

#endif

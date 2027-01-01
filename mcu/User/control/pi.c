#include "pi.h"

static float pi_clamp(float x, float lo, float hi)
{
    if (x < lo)
    {
        return lo;
    }
    if (x > hi)
    {
        return hi;
    }
    return x;
}

void Pi_Init(PiCtrl_t *pi, float kp, float ki, float kaw, float dt, float out_limit)
{
    if (pi == 0)
    {
        return;
    }

    if (out_limit < 0.0f)
    {
        out_limit = -out_limit;
    }

    pi->kp        = kp;
    pi->ki        = ki;
    pi->kaw       = kaw;
    pi->dt        = dt;
    pi->out_limit = out_limit;
    pi->integ     = 0.0f;
    pi->out       = 0.0f;
    pi->err       = 0.0f;
}

void Pi_Reset(PiCtrl_t *pi)
{
    if (pi == 0)
    {
        return;
    }
    pi->integ = 0.0f;
    pi->out   = 0.0f;
    pi->err   = 0.0f;
}

void Pi_SetGains(PiCtrl_t *pi, float kp, float ki, float kaw, float dt, float out_limit)
{
    if (pi == 0)
    {
        return;
    }

    if (out_limit < 0.0f)
    {
        out_limit = -out_limit;
    }

    pi->kp        = kp;
    pi->ki        = ki;
    pi->kaw       = kaw;
    pi->dt        = dt;
    pi->out_limit = out_limit;

    /* 保留积分状态，只按新限幅收紧，避免改参瞬间输出跳变 */
    pi->integ = pi_clamp(pi->integ, -out_limit, out_limit);
    pi->out   = pi_clamp(pi->out, -out_limit, out_limit);
}

void Pi_Track(PiCtrl_t *pi, float output)
{
    if (pi == 0)
    {
        return;
    }
    pi->out   = pi_clamp(output, -pi->out_limit, pi->out_limit);
    pi->integ = pi->out;
    pi->err   = 0.0f;
}

float Pi_CalcUnsat(PiCtrl_t *pi, float ref, float fb)
{
    if (pi == 0)
    {
        return 0.0f;
    }
    pi->err = ref - fb;
    return pi->kp * pi->err + pi->integ;
}

void Pi_ApplyUpdate(PiCtrl_t *pi, float u_unsat, float u_applied)
{
    if (pi == 0)
    {
        return;
    }
    pi->integ += pi->dt * (pi->ki * pi->err + pi->kaw * (u_applied - u_unsat));
    pi->integ = pi_clamp(pi->integ, -pi->out_limit, pi->out_limit);
    pi->out   = pi_clamp(u_applied, -pi->out_limit, pi->out_limit);
}

void Pi_HoldOutput(PiCtrl_t *pi, float u_out)
{
    if (pi == 0)
    {
        return;
    }
    pi->out = pi_clamp(u_out, -pi->out_limit, pi->out_limit);
}

void Pi_PresetForTarget(PiCtrl_t *pi, float v_target, float ref, float fb)
{
    float e;
    float integ_pre;

    if (pi == 0)
    {
        return;
    }

    e = ref - fb;
    integ_pre = v_target - pi->kp * e;
    pi->err   = e;
    pi->integ = pi_clamp(integ_pre, -pi->out_limit, pi->out_limit);
    pi->out   = pi_clamp(pi->kp * pi->err + pi->integ, -pi->out_limit, pi->out_limit);
}

float Pi_Calc(PiCtrl_t *pi, float ref, float fb)
{
    float u_unsat;
    float u;

    if (pi == 0)
    {
        return 0.0f;
    }

    u_unsat = Pi_CalcUnsat(pi, ref, fb);
    u = pi_clamp(u_unsat, -pi->out_limit, pi->out_limit);
    Pi_ApplyUpdate(pi, u_unsat, u);
    return u;
}

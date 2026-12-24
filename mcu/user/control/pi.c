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

float Pi_Calc(PiCtrl_t *pi, float ref, float fb)
{
    float e;
    float u_unsat;
    float u;

    if (pi == 0)
    {
        return 0.0f;
    }

    e = ref - fb;
    u_unsat = pi->kp * e + pi->integ;
    u = pi_clamp(u_unsat, -pi->out_limit, pi->out_limit);

    pi->integ += pi->dt * (pi->ki * e + pi->kaw * (u - u_unsat));
    pi->integ = pi_clamp(pi->integ, -pi->out_limit, pi->out_limit);

    pi->err = e;
    pi->out = u;
    return u;
}

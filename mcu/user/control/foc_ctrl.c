#include "foc_ctrl.h"

#include <math.h>

#define FOC_CTRL_INV_SQRT3 0.57735026918962576451f

static float foc_ctrl_clamp(float x, float lo, float hi)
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

static float foc_ctrl_voltage_clamp(const CtlParams_t *cfg)
{
    float v_clamp = cfg->vbus_max_v * cfg->v_util * FOC_CTRL_INV_SQRT3;
    return (v_clamp > 0.0f) ? v_clamp : 1.0f;
}

void FocCtrl_Init(FocCtrl_t *c, const CtlParams_t *cfg)
{
    float v_clamp;

    if (c == 0 || cfg == 0)
    {
        return;
    }

    /* PI 输出先按最大母线电压估算绝对上限，实际周期内再由圆限幅按 vbus 收紧 */
    v_clamp = foc_ctrl_voltage_clamp(cfg);

    Pi_Init(&c->pi_d, cfg->kp_d, cfg->ki_d, cfg->kaw_d, CTRL_TS_S, v_clamp);
    Pi_Init(&c->pi_q, cfg->kp_q, cfg->ki_q, cfg->kaw_q, CTRL_TS_S, v_clamp);
    c->applied_revision = cfg->revision;
}

void FocCtrl_Reset(FocCtrl_t *c)
{
    if (c == 0)
    {
        return;
    }
    Pi_Reset(&c->pi_d);
    Pi_Reset(&c->pi_q);
}

void FocCtrl_Run(FocCtrl_t *c, const CtlParams_t *cfg, const FocInput_t *in, FocOutput_t *out)
{
    FocAbc_t i_abc;
    FocAlphaBeta_t i_ab;
    FocDq_t i_dq;
    FocDq_t v_dq;
    FocAlphaBeta_t v_ab;
    float theta;
    float id_ref;
    float iq_ref;
    float v_max;
    float vd_unlim;
    float vq_unlim;
    float scale;

    if (c == 0 || cfg == 0 || in == 0 || out == 0)
    {
        return;
    }

    /* 在线改参：只在控制周期开头比较版本号并整体重装增益，积分器保持不变 */
    if (c->applied_revision != cfg->revision)
    {
        float v_clamp = foc_ctrl_voltage_clamp(cfg);
        Pi_SetGains(&c->pi_d, cfg->kp_d, cfg->ki_d, cfg->kaw_d, CTRL_TS_S, v_clamp);
        Pi_SetGains(&c->pi_q, cfg->kp_q, cfg->ki_q, cfg->kaw_q, CTRL_TS_S, v_clamp);
        c->applied_revision = cfg->revision;
    }

    theta = Foc_GetElecAngle(in->theta_mech_rad, cfg->pole_pairs, cfg->theta_offset_rad);
    out->theta_elec_rad = theta;

    i_abc.a = in->ia;
    i_abc.b = in->ib;
    i_abc.c = in->ic;
    Foc_Clarke(&i_abc, &i_ab);
    Foc_Park(&i_ab, theta, &i_dq);
    out->id_a = i_dq.d;
    out->iq_a = i_dq.q;

    id_ref = foc_ctrl_clamp(in->id_ref_a, -cfg->i_limit_a, cfg->i_limit_a);
    iq_ref = foc_ctrl_clamp(in->iq_ref_a, -cfg->i_limit_a, cfg->i_limit_a);
    out->id_ref_a = id_ref;
    out->iq_ref_a = iq_ref;
    out->enabled  = in->enable ? 1u : 0u;

    if (!in->enable)
    {
        /* 关断：清积分器，输出零矢量对应的 50% 占空比（实际功率级由 PWM 使能位关断） */
        FocCtrl_Reset(c);
        out->vd_v = 0.0f;
        out->vq_v = 0.0f;
        out->v_limit_v = 0.0f;
        out->duty[0] = 0.5f;
        out->duty[1] = 0.5f;
        out->duty[2] = 0.5f;
        return;
    }

    v_max = (in->vbus_v > 0.0f) ? (cfg->v_util * in->vbus_v * FOC_CTRL_INV_SQRT3) : 0.0f;
    out->v_limit_v = v_max;

    vd_unlim = Pi_Calc(&c->pi_d, id_ref, i_dq.d);
    vq_unlim = Pi_Calc(&c->pi_q, iq_ref, i_dq.q);
    out->vd_v = vd_unlim;
    out->vq_v = vq_unlim;

    scale = Foc_LimitVoltageCircle(&out->vd_v, &out->vq_v, v_max);
    if (scale < 1.0f)
    {
        /* 圆限幅生效时把限掉的电压差额也按 kaw 反算回积分器，避免合成电压饱和时积分积累 */
        c->pi_d.integ = foc_ctrl_clamp(
            c->pi_d.integ + CTRL_TS_S * cfg->kaw_d * (out->vd_v - vd_unlim),
            -c->pi_d.out_limit, c->pi_d.out_limit);
        c->pi_q.integ = foc_ctrl_clamp(
            c->pi_q.integ + CTRL_TS_S * cfg->kaw_q * (out->vq_v - vq_unlim),
            -c->pi_q.out_limit, c->pi_q.out_limit);
    }

    v_dq.d = out->vd_v;
    v_dq.q = out->vq_v;
    Foc_InvPark(&v_dq, theta, &v_ab);
    Foc_Svpwm(&v_ab, in->vbus_v, out->duty);
}

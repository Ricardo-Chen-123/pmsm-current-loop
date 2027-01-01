#include "foc_ctrl.h"

#include <math.h>

#define FOC_CTRL_INV_SQRT3    0.57735026918962576451f
#define FOC_CTRL_HALF_SQRT3   0.86602540378443864676f
#define FOC_OBS_SUBSTEPS      10u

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

    v_clamp = foc_ctrl_voltage_clamp(cfg);
    Pi_Init(&c->pi_d, cfg->kp_d, cfg->ki_d, cfg->kaw_d, CTRL_TS_S, v_clamp);
    Pi_Init(&c->pi_q, cfg->kp_q, cfg->ki_q, cfg->kaw_q, CTRL_TS_S, v_clamp);
    c->applied_revision = cfg->revision;

    c->strategy = FOC_REC_A_CONTINUOUS;
    c->ramp_rate_a_per_s = 100.0f;
    c->iq_ramp_a = 0.0f;
    c->ramp_active = 0u;
    c->was_interrupted = 0u;
    c->vd_hold_v = 0.0f;
    c->vq_hold_v = 0.0f;

    c->obs_feedback_for_recovery = 0u;
    c->diode_vf_v = 0.8f;
    c->r_leg_ohm = 0.012f;
    c->obs_d_v = 2.0f;
    c->obs_q_v = 2.0f;
    c->obs_id = 0.0f;
    c->obs_iq = 0.0f;
    c->obs_elapsed_s = 0.0f;
}

void FocCtrl_Reset(FocCtrl_t *c)
{
    if (c == 0)
    {
        return;
    }
    Pi_Reset(&c->pi_d);
    Pi_Reset(&c->pi_q);
    c->iq_ramp_a = 0.0f;
    c->ramp_active = 0u;
    c->was_interrupted = 0u;
    c->vd_hold_v = 0.0f;
    c->vq_hold_v = 0.0f;
    c->obs_id = 0.0f;
    c->obs_iq = 0.0f;
    c->obs_elapsed_s = 0.0f;
}

void FocCtrl_SetRecovery(FocCtrl_t *c, FocRecStrategy_t strategy,
                         float iq_ramp_rate_a_per_s, uint8_t obs_use_for_recovery)
{
    if (c == 0)
    {
        return;
    }
    if ((int)strategy < (int)FOC_REC_A_CONTINUOUS || (int)strategy > (int)FOC_REC_D_BUMPLESS)
    {
        strategy = FOC_REC_A_CONTINUOUS;
    }
    c->strategy = strategy;
    c->ramp_rate_a_per_s = (iq_ramp_rate_a_per_s > 0.0f) ? iq_ramp_rate_a_per_s : 100.0f;
    c->obs_feedback_for_recovery = (obs_use_for_recovery != 0u) ? 1u : 0u;
    if (strategy != FOC_REC_C_REF_RAMP)
    {
        c->ramp_active = 0u;
    }
}

float FocCtrl_ObserverErrorBound(float e0, float D, float rs_ohm, float L_h, float t_s)
{
    float ratio;
    float decay;

    if (rs_ohm <= 0.0f || L_h <= 0.0f || t_s <= 0.0f)
    {
        return (t_s == 0.0f && rs_ohm > 0.0f && L_h > 0.0f) ? fabsf(e0) : 0.0f;
    }
    if (D < 0.0f)
    {
        D = -D;
    }
    ratio = rs_ohm / L_h;
    decay = expf(-ratio * t_s);
    return fabsf(e0) * decay + (D / rs_ohm) * (1.0f - decay);
}

/*
 * 拓扑感知开环电流观测器推进一步（前向 Euler，P1 §4.2）。
 * 关键纪律：中断期间输入电压按中断桥拓扑（体二极管续流 / 低边回路电阻）计算，
 * 严禁把 MCU 最后一次命令 v_dq* 当成实际加到电机上的电压。
 * 正常态用有效采样锚定观测器初值；角度来自编码器（非无位置传感器纯开环）。
 */
/*
 * 拓扑感知开环电流观测器推进一步（控制周期内做 FOC_OBS_SUBSTEPS 个细分 Euler 子步）。
 * 为什么分子步：Ls 仅 mH 级，若 100 us 内只按观测器电流初值选一次二极管方向并施加整段 V_DC+V_F，
 * 单步电流就会越过零点后发散抖振；细分内插是模型内部因果积分，不读取未来采样。
 * 中断电压严格按桥拓扑计算，严禁把最后一次命令 v_dq* 当成桥端实际电压。
 */
static void foc_obs_step(FocCtrl_t *c, const CtlParams_t *cfg, const FocInput_t *in,
                         float theta, uint8_t mode)
{
    const uint32_t n_sub = FOC_OBS_SUBSTEPS;
    const float dt_sub = CTRL_TS_S / (float)FOC_OBS_SUBSTEPS;
    uint32_t k;

    for (k = 0u; k < n_sub; k++)
    {
        float th_s = theta + in->omega_e_rad_s * dt_sub * ((float)k + 0.5f);
        float s_th = sinf(th_s);
        float c_th = cosf(th_s);
        float al_i, be_i, ia, ib, ic;
        float va, vb, vc, al_v, be_v, vd_b, vq_b;
        float id_old, iq_old;

        /* 由观测器 dq 状态反算三相观测电流（与 foc_math.c 的 InvPark + 逆 Clarke 一致） */
        al_i = c->obs_id * c_th - c->obs_iq * s_th;
        be_i = c->obs_id * s_th + c->obs_iq * c_th;
        ia = al_i;
        ib = -0.5f * al_i + FOC_CTRL_HALF_SQRT3 * be_i;
        ic = -0.5f * al_i - FOC_CTRL_HALF_SQRT3 * be_i;

        if (mode == FOC_BRIDGE_HIZ)
        {
            va = (ia > 0.0f) ? (-c->diode_vf_v) : (in->vbus_v + c->diode_vf_v);
            vb = (ib > 0.0f) ? (-c->diode_vf_v) : (in->vbus_v + c->diode_vf_v);
            vc = (ic > 0.0f) ? (-c->diode_vf_v) : (in->vbus_v + c->diode_vf_v);
        }
        else
        {
            va = -c->r_leg_ohm * ia;
            vb = -c->r_leg_ohm * ib;
            vc = -c->r_leg_ohm * ic;
        }

        /* Clarke + Park（手写内联，公式与 foc_math.c 相同） */
        al_v = (2.0f * va - vb - vc) * (1.0f / 3.0f);
        be_v = (vb - vc) * FOC_CTRL_INV_SQRT3;
        vd_b = al_v * c_th + be_v * s_th;
        vq_b = -al_v * s_th + be_v * c_th;

        id_old = c->obs_id;
        iq_old = c->obs_iq;
        c->obs_id = id_old + (dt_sub / cfg->ld_h) *
                    (vd_b - cfg->rs_ohm * id_old + in->omega_e_rad_s * cfg->lq_h * iq_old);
        c->obs_iq = iq_old + (dt_sub / cfg->lq_h) *
                    (vq_b - cfg->rs_ohm * iq_old -
                     in->omega_e_rad_s * (cfg->ld_h * id_old + cfg->flux_wb));
    }
    c->obs_elapsed_s += CTRL_TS_S;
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
    float iq_target;
    float iq_ref;
    float v_max;
    float vd_unlim;
    float vq_unlim;
    uint8_t mode;
    uint8_t interrupted;
    uint8_t recovering_now;
    float fb_pi_d;
    float fb_pi_q;

    if (c == 0 || cfg == 0 || in == 0 || out == 0)
    {
        return;
    }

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
    iq_target = foc_ctrl_clamp(in->iq_ref_a, -cfg->i_limit_a, cfg->i_limit_a);
    out->id_ref_a = id_ref;

    mode = in->bridge_mode;
    if (mode != FOC_BRIDGE_HIZ && mode != FOC_BRIDGE_LS_ON)
    {
        mode = FOC_BRIDGE_NORMAL;
    }
    interrupted = (mode != FOC_BRIDGE_NORMAL) ? 1u : 0u;
    recovering_now = (c->was_interrupted != 0u && interrupted == 0u) ? 1u : 0u;
    out->bridge_mode = mode;

    if (!in->enable)
    {
        FocCtrl_Reset(c);
        out->enabled = 0u;
        out->vd_v = 0.0f;
        out->vq_v = 0.0f;
        out->v_limit_v = 0.0f;
        out->iq_ref_a = 0.0f;
        out->obs_id_a = 0.0f;
        out->obs_iq_a = 0.0f;
        out->obs_bound_a = 0.0f;
        out->duty[0] = 0.5f;
        out->duty[1] = 0.5f;
        out->duty[2] = 0.5f;
        return;
    }
    out->enabled = 1u;

    v_max = (in->vbus_v > 0.0f) ? (cfg->v_util * in->vbus_v * FOC_CTRL_INV_SQRT3) : 0.0f;
    out->v_limit_v = v_max;

    /* ---- 1. 确定本拍 PI 参考值（策略 C 恢复后参考斜坡） ---- */
    iq_ref = iq_target;
    if (c->strategy == FOC_REC_C_REF_RAMP)
    {
        if (recovering_now)
        {
            c->iq_ramp_a = foc_ctrl_clamp(i_dq.q, -cfg->i_limit_a, cfg->i_limit_a);
            c->ramp_active = 1u;
        }
        if (c->ramp_active != 0u && !interrupted)
        {
            float step = c->ramp_rate_a_per_s * CTRL_TS_S;
            if (c->iq_ramp_a < iq_target - step)
            {
                c->iq_ramp_a += step;
            }
            else if (c->iq_ramp_a > iq_target + step)
            {
                c->iq_ramp_a -= step;
            }
            else
            {
                c->iq_ramp_a = iq_target;
                c->ramp_active = 0u;
            }
            iq_ref = c->iq_ramp_a;
        }
        else if (c->ramp_active != 0u)
        {
            iq_ref = c->iq_ramp_a;
        }
    }
    else
    {
        c->ramp_active = 0u;
    }
    out->iq_ref_a = iq_ref;

    /* ---- 2. 策略 D 恢复沿：解析积分器预置（限幅投影 + 可选观测器 e+） ---- */
    fb_pi_d = i_dq.d;
    fb_pi_q = i_dq.q;
    if (c->strategy == FOC_REC_D_BUMPLESS && recovering_now)
    {
        float vd_target = c->vd_hold_v;
        float vq_target = c->vq_hold_v;

        if (c->obs_feedback_for_recovery != 0u)
        {
            /* 本拍预置与 PI 计算使用同一反馈源，保证 kp*e 在代数上精确抵消 */
            fb_pi_d = c->obs_id;
            fb_pi_q = c->obs_iq;
        }
        Foc_LimitVoltageCircle(&vd_target, &vq_target, v_max);
        Pi_PresetForTarget(&c->pi_d, vd_target, id_ref, fb_pi_d);
        Pi_PresetForTarget(&c->pi_q, vq_target, iq_ref, fb_pi_q);
        /* 预置后紧接正常一拍 PI 计算，恢复拍输出电压即等于限幅后的 v_target（线性区内） */
    }

    /* ---- 3. PI 计算与积分器状态更新（按策略区分中断期是否冻结） ---- */
    vd_unlim = Pi_CalcUnsat(&c->pi_d, id_ref, fb_pi_d);
    vq_unlim = Pi_CalcUnsat(&c->pi_q, iq_ref, fb_pi_q);
    out->vd_v = vd_unlim;
    out->vq_v = vq_unlim;
    Foc_LimitVoltageCircle(&out->vd_v, &out->vq_v, v_max);

    if (interrupted && c->strategy != FOC_REC_A_CONTINUOUS)
    {
        /* B / C / D：中断期冻结积分器，仅更新指令输出供遥测与观测对照 */
        Pi_HoldOutput(&c->pi_d, out->vd_v);
        Pi_HoldOutput(&c->pi_q, out->vq_v);
    }
    else
    {
        /* 正常态、或策略 A 中断期：PI 照常积分；积分更新以圆限幅后的最终电压做精确回代 */
        Pi_ApplyUpdate(&c->pi_d, vd_unlim, out->vd_v);
        Pi_ApplyUpdate(&c->pi_q, vq_unlim, out->vq_v);

        if (!interrupted)
        {
            c->vd_hold_v = out->vd_v;
            c->vq_hold_v = out->vq_v;
        }
    }

    /* ---- 4. 拓扑感知开环观测器（正常态锚定测量初值，中断态按桥拓扑推进） ---- */
    if (!interrupted)
    {
        c->obs_id = i_dq.d;
        c->obs_iq = i_dq.q;
        c->obs_elapsed_s = 0.0f;
        out->obs_bound_a = 0.0f;
    }
    else
    {
        foc_obs_step(c, cfg, in, theta, mode);
        {
            float bd = FocCtrl_ObserverErrorBound(0.0f, c->obs_d_v, cfg->rs_ohm, cfg->ld_h, c->obs_elapsed_s);
            float bq = FocCtrl_ObserverErrorBound(0.0f, c->obs_q_v, cfg->rs_ohm, cfg->lq_h, c->obs_elapsed_s);
            out->obs_bound_a = (bd > bq) ? bd : bq;
        }
    }
    out->obs_id_a = c->obs_id;
    out->obs_iq_a = c->obs_iq;

    c->was_interrupted = interrupted;

    /* ---- 5. 控制器指令占空比（物理桥在中断期由 MOE/COAST 决定，不看此 duty） ---- */
    v_dq.d = out->vd_v;
    v_dq.q = out->vq_v;
    Foc_InvPark(&v_dq, theta, &v_ab);
    Foc_Svpwm(&v_ab, in->vbus_v, out->duty);
}

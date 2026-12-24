#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "foc_math.h"
#include "foc_ctrl.h"
#include "pi.h"
#include "srv_param.h"
#include "srv_snapshot.h"

#define TEST_PI_F 3.14159265358979323846f
#define TEST_TWO_PI (2.0f * TEST_PI_F)

static int g_fail = 0;
static int g_check = 0;

static void check(int cond, const char *name)
{
    g_check++;
    if (!cond)
    {
        g_fail++;
        printf("[FAIL] %s\n", name);
    }
    else
    {
        printf("[PASS] %s\n", name);
    }
}

static int nearf(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void test_clarke_park(void)
{
    FocAbc_t abc;
    FocAlphaBeta_t ab;
    FocDq_t dq;
    FocAlphaBeta_t ab2;
    float th = 0.7f;
    float one = 1.0f;

    abc.a = cosf(th);
    abc.b = cosf(th - TEST_TWO_PI / 3.0f);
    abc.c = cosf(th + TEST_TWO_PI / 3.0f);
    Foc_Clarke(&abc, &ab);
    check(nearf(ab.alpha, cosf(th), 1e-5f) && nearf(ab.beta, sinf(th), 1e-5f),
          "Clarke equal-amplitude maps balanced 3-phase to unit alpha-beta");

    abc.a += one; abc.b += one; abc.c += one;
    Foc_Clarke(&abc, &ab2);
    check(nearf(ab2.alpha, ab.alpha, 1e-5f) && nearf(ab2.beta, ab.beta, 1e-5f),
          "Clarke rejects zero-sequence component");

    Foc_Park(&ab, th, &dq);
    check(nearf(dq.d, 1.0f, 1e-5f) && nearf(dq.q, 0.0f, 1e-5f),
          "Park aligned with rotor gives id=1, iq=0");

    Foc_InvPark(&dq, th, &ab2);
    check(nearf(ab2.alpha, ab.alpha, 1e-5f) && nearf(ab2.beta, ab.beta, 1e-5f),
          "InvPark is inverse of Park");
}

static void test_angle(void)
{
    check(nearf(Foc_WrapAngle(-0.5f * TEST_PI_F), 1.5f * TEST_PI_F, 1e-5f),
          "WrapAngle maps -pi/2 to 3pi/2");
    check(nearf(Foc_WrapAngle(TEST_TWO_PI + 0.3f), 0.3f, 1e-5f),
          "WrapAngle wraps 2pi+0.3 to 0.3");
    check(nearf(Foc_GetElecAngle(0.1f, 7.0f, 0.2f), 0.9f, 1e-5f),
          "Electrical angle = mech * pole_pairs + offset");
}

static void test_circle_limit(void)
{
    float vd = 6.0f;
    float vq = 8.0f;
    float scale = Foc_LimitVoltageCircle(&vd, &vq, 5.0f);
    check(nearf(scale, 0.5f, 1e-6f) && nearf(vd, 3.0f, 1e-5f) && nearf(vq, 4.0f, 1e-5f) &&
          nearf(sqrtf(vd * vd + vq * vq), 5.0f, 1e-5f),
          "Circle limit scales vector to radius keeping direction");

    vd = 3.0f; vq = 4.0f;
    scale = Foc_LimitVoltageCircle(&vd, &vq, 5.0f);
    check(nearf(scale, 1.0f, 1e-7f) && nearf(vd, 3.0f, 1e-7f) && nearf(vq, 4.0f, 1e-7f),
          "Circle limit leaves vector inside circle untouched");
}

static void test_svpwm(void)
{
    FocAlphaBeta_t vab;
    float duty[3];
    float vbus = 24.0f;
    float vmag = 5.0f;
    float ang;
    float va, vb, vc, mean;
    FocAbc_t abc;
    FocAlphaBeta_t rec;
    int k;
    int ok = 1;

    vab.alpha = 0.0f; vab.beta = 0.0f;
    Foc_Svpwm(&vab, vbus, duty);
    check(nearf(duty[0], 0.5f, 1e-7f) && nearf(duty[1], 0.5f, 1e-7f) && nearf(duty[2], 0.5f, 1e-7f),
          "SVPWM zero voltage gives 50% duty on all phases");

    vab.alpha = vbus / sqrtf(3.0f); vab.beta = 0.0f;
    Foc_Svpwm(&vab, vbus, duty);
    check(nearf(duty[0], 0.9330127f, 1e-4f) && nearf(duty[1], 0.0669873f, 1e-4f) &&
          nearf(duty[2], 0.0669873f, 1e-4f),
          "SVPWM at linear limit (Vbus/sqrt3) gives expected duties");

    /* 任意角度：占空比 -> 相电压（去零序）-> Clarke 应还原输入 alpha-beta */
    for (k = 0; k < 12; k++)
    {
        ang = 0.37f + 0.5f * (float)k;
        vab.alpha = vmag * cosf(ang);
        vab.beta  = vmag * sinf(ang);
        Foc_Svpwm(&vab, vbus, duty);
        if (duty[0] < 0.0f || duty[0] > 1.0f || duty[1] < 0.0f || duty[1] > 1.0f ||
            duty[2] < 0.0f || duty[2] > 1.0f)
        {
            ok = 0;
        }
        va = duty[0] * vbus;
        vb = duty[1] * vbus;
        vc = duty[2] * vbus;
        mean = (va + vb + vc) / 3.0f;
        abc.a = va - mean;
        abc.b = vb - mean;
        abc.c = vc - mean;
        Foc_Clarke(&abc, &rec);
        if (!nearf(rec.alpha, vab.alpha, 1e-4f) || !nearf(rec.beta, vab.beta, 1e-4f))
        {
            ok = 0;
        }
    }
    check(ok, "SVPWM reproduces alpha-beta voltage over 12 angles");

    vab.alpha = 100.0f; vab.beta = -80.0f;
    Foc_Svpwm(&vab, vbus, duty);
    check(duty[0] >= 0.0f && duty[0] <= 1.0f && duty[1] >= 0.0f && duty[1] <= 1.0f &&
          duty[2] >= 0.0f && duty[2] <= 1.0f,
          "SVPWM clamps duty to [0,1] under overmodulation");

    Foc_Svpwm(&vab, 0.0f, duty);
    check(nearf(duty[0], 0.5f, 1e-7f) && nearf(duty[1], 0.5f, 1e-7f) && nearf(duty[2], 0.5f, 1e-7f),
          "SVPWM invalid Vbus falls back to 50% duty");
}

static void test_pi(void)
{
    PiCtrl_t pi;
    float u;
    int k;

    Pi_Init(&pi, 1.0f, 10.0f, 10.0f, 0.001f, 100.0f);
    for (k = 0; k < 100; k++)
    {
        u = Pi_Calc(&pi, 1.0f, 0.0f);
    }
    check(nearf(u, 1.99f, 1e-4f) && nearf(pi.integ, 1.0f, 1e-4f),
          "PI unsaturated step integrates at ki*dt");

    Pi_Init(&pi, 1.0f, 10.0f, 10.0f, 0.001f, 1.0f);
    for (k = 0; k < 1000; k++)
    {
        u = Pi_Calc(&pi, 100.0f, 0.0f);
    }
    check(nearf(u, 1.0f, 1e-5f) && pi.integ <= 1.0f + 1e-5f && pi.integ >= 0.0f,
          "PI output and integrator stay bounded under sustained saturation");

    /* 饱和后给定归零、对象已有输出：输出应迅速回落，不留积分残量 */
    for (k = 0; k < 200; k++)
    {
        u = Pi_Calc(&pi, 0.0f, 0.9f);
    }
    check(u < 0.2f && pi.integ < 0.3f, "PI unwinds quickly after saturation ends");

    Pi_Init(&pi, 2.0f, 5.0f, 0.0f, 0.001f, 10.0f);
    Pi_Track(&pi, 3.0f);
    u = Pi_Calc(&pi, 0.0f, 0.0f);
    check(nearf(u, 3.0f, 1e-5f) && nearf(pi.integ, 3.0f, 1e-5f),
          "Pi_Track presets integrator for bumpless transfer");

    /* 在线改参：换增益但保留积分器与已有输出（无扰） */
    Pi_Init(&pi, 1.0f, 10.0f, 10.0f, 0.001f, 100.0f);
    for (k = 0; k < 100; k++)
    {
        u = Pi_Calc(&pi, 1.0f, 0.0f);
    }
    {
        float integ_before = pi.integ;
        Pi_SetGains(&pi, 2.0f, 20.0f, 10.0f, 0.001f, 50.0f);
        check(nearf(pi.kp, 2.0f, 1e-6f) && nearf(pi.ki, 20.0f, 1e-6f) &&
              nearf(pi.kaw, 10.0f, 1e-6f) && nearf(pi.out_limit, 50.0f, 1e-6f) &&
              nearf(pi.integ, integ_before, 1e-6f),
              "Pi_SetGains swaps gains and keeps integrator");
    }

    /* 新限幅比当前积分小：积分与输出被压进新限幅 */
    Pi_Init(&pi, 1.0f, 10.0f, 10.0f, 0.001f, 100.0f);
    for (k = 0; k < 100; k++)
    {
        u = Pi_Calc(&pi, 100.0f, 0.0f);
    }
    Pi_SetGains(&pi, 1.0f, 10.0f, 10.0f, 0.001f, 1.0f);
    check(pi.integ <= 1.0f + 1e-5f && pi.integ >= -1.0f - 1e-5f &&
          pi.out <= 1.0f + 1e-5f && pi.out >= -1.0f - 1e-5f,
          "Pi_SetGains clamps integrator and output into new limit");
}

static void test_foc_closed_loop(void)
{
    CtlParams_t cfg;
    FocCtrl_t ctrl;
    FocInput_t in;
    FocOutput_t out;
    float id = 0.0f;
    float iq = 0.0f;
    float alpha_decay;
    float v_alpha, v_beta, va, vb, vc, mean;
    float iq_ref = 5.0f;
    float max_dev = 0.0f;
    float max_vmag = 0.0f;
    int k;
    int ok = 1;

    Cfg_LoadDefaults(&cfg);
    check(Cfg_Validate(&cfg), "Default CtlParams passes validation");
    FocCtrl_Init(&ctrl, &cfg);

    /* 转子静止、theta_offset=0：dq 退化为静止 αβ；用 R-L 对象的一阶精确离散更新 */
    alpha_decay = expf(-cfg.rs_ohm * CTRL_TS_S / cfg.lq_h);

    in.ia = 0.0f; in.ib = 0.0f; in.ic = 0.0f;
    in.theta_mech_rad = 0.0f;
    in.vbus_v = 24.0f;
    in.id_ref_a = 0.0f;
    in.iq_ref_a = iq_ref;
    in.enable = 1;

    for (k = 0; k < 300; k++)
    {
        /* 静止 αβ 电流 -> 三相（等幅值反 Clarke） */
        in.ia = id;
        in.ib = -0.5f * id + 0.86602540378f * iq;
        in.ic = -0.5f * id - 0.86602540378f * iq;

        FocCtrl_Run(&ctrl, &cfg, &in, &out);

        /* 由占空比还原实际施加的 αβ 电压（浮地中性点去零序） */
        va = out.duty[0] * in.vbus_v;
        vb = out.duty[1] * in.vbus_v;
        vc = out.duty[2] * in.vbus_v;
        mean = (va + vb + vc) / 3.0f;
        va -= mean; vb -= mean; vc -= mean;
        v_alpha = va;
        v_beta = (vb - vc) * 0.5773502691896258f;

        /* R-L 对象：dI/dt = (V - R*I)/L，按 Ts 精确离散 */
        id = id * alpha_decay + (v_alpha / cfg.rs_ohm) * (1.0f - alpha_decay);
        iq = iq * alpha_decay + (v_beta / cfg.rs_ohm) * (1.0f - alpha_decay);

        if (out.duty[0] < 0.0f || out.duty[0] > 1.0f || out.duty[1] < 0.0f || out.duty[1] > 1.0f ||
            out.duty[2] < 0.0f || out.duty[2] > 1.0f)
        {
            ok = 0;
        }
        if (!(out.vd_v == out.vd_v) || !(out.vq_v == out.vq_v) || !(out.iq_a == out.iq_a))
        {
            ok = 0;
        }
        if (sqrtf(out.vd_v * out.vd_v + out.vq_v * out.vq_v) > out.v_limit_v + 1e-3f)
        {
            ok = 0;
        }
        if (out.v_limit_v > max_vmag)
        {
            max_vmag = out.v_limit_v;
        }
        if (k > 100)
        {
            float dev = fabsf(iq - iq_ref);
            if (dev > max_dev)
            {
                max_dev = dev;
            }
        }
    }

    check(ok, "FocCtrl closed loop stays finite, within duty/voltage limits");
    check(max_dev < 0.35f && fabsf(id) < 0.35f,
          "FocCtrl closed loop tracks 5 A iq step (steady error < 0.35 A, id small)");
    check(fabsf(iq - iq_ref) < 0.25f, "FocCtrl final iq within 5% of reference");
    check(max_vmag > 0.0f && max_vmag <= 24.0f * 0.95f / sqrtf(3.0f) + 1e-4f,
          "Voltage limit matches v_util * Vbus / sqrt(3)");

    in.enable = 0;
    FocCtrl_Run(&ctrl, &cfg, &in, &out);
    check(out.enabled == 0 && nearf(out.duty[0], 0.5f, 1e-7f) &&
          nearf(out.duty[1], 0.5f, 1e-7f) && nearf(out.duty[2], 0.5f, 1e-7f) &&
          nearf(ctrl.pi_d.integ, 0.0f, 1e-7f),
          "FocCtrl disabled outputs neutral duty and resets PI");
}

static void test_config(void)
{
    CtlParams_t p;
    CtlParams_t bad;

    Cfg_LoadDefaults(&p);
    check(nearf(p.pole_pairs, 7.0f, 1e-6f) && p.kp_d > 0.0f && p.ki_d > 0.0f && p.kaw_d > 0.0f,
          "Defaults load expected M3508 pole pairs and PI gains");

    bad = p;
    bad.ld_h = 0.0f;
    check(!Cfg_Validate(&bad), "Validation rejects zero inductance");

    bad = p;
    bad.kp_d = 0.0f / 0.0f;
    check(!Cfg_Validate(&bad), "Validation rejects NaN gain");

    bad = p;
    bad.vbus_min_v = 30.0f;
    bad.vbus_max_v = 20.0f;
    check(!Cfg_Validate(&bad), "Validation rejects vbus min > max");
}

static void test_param_service(void)
{
    CtlParams_t p;
    const CtlParams_t *a0;
    const CtlParams_t *a1;

    SrvParam_Init();
    a0 = SrvParam_GetActive();
    check(SrvParam_GetRevision() == 0u, "Param service starts at revision 0");

    Cfg_LoadDefaults(&p);
    p.kp_q = p.kp_q * 1.5f;
    p.revision = 99u;   /* 调用方填写无效，会被服务层覆盖 */
    check(SrvParam_Update(&p), "SrvParam_Update accepts valid params");

    a1 = SrvParam_GetActive();
    check(a1 != a0 && SrvParam_GetRevision() == 1u && nearf(a1->kp_q, p.kp_q, 1e-6f) &&
          a1->revision == 1u,
          "Update writes inactive buffer, bumps revision and switches pointer");

    check(nearf(a0->kp_q, p.kp_q / 1.5f, 1e-5f) && a0->revision == 0u,
          "Old active buffer stays untouched after pointer switch");

    p.ld_h = -1.0f;
    check(!SrvParam_Update(&p) && SrvParam_GetActive() == a1 && SrvParam_GetRevision() == 1u,
          "Invalid params rejected without switching buffer or revision");
}

static void test_foc_hot_update(void)
{
    CtlParams_t cfg;
    CtlParams_t cfg2;
    FocCtrl_t ctrl;
    FocInput_t in;
    FocOutput_t out;
    float old_kp_q;
    float integ_before;
    int k;

    Cfg_LoadDefaults(&cfg);
    FocCtrl_Init(&ctrl, &cfg);
    check(ctrl.applied_revision == cfg.revision && nearf(ctrl.pi_q.kp, cfg.kp_q, 1e-6f),
          "FocCtrl_Init records cfg revision");

    in.ia = 0.0f; in.ib = 0.0f; in.ic = 0.0f;
    in.theta_mech_rad = 0.0f;
    in.vbus_v = 24.0f;
    in.id_ref_a = 0.0f;
    in.iq_ref_a = 5.0f;
    in.enable = 1u;
    for (k = 0; k < 20; k++)
    {
        FocCtrl_Run(&ctrl, &cfg, &in, &out);
    }

    old_kp_q = ctrl.pi_q.kp;
    cfg2 = cfg;
    cfg2.kp_q = cfg.kp_q * 2.0f;
    cfg2.ki_q = cfg.ki_q * 3.0f;
    cfg2.revision = cfg.revision;   /* 未 bump 版本号 */
    FocCtrl_Run(&ctrl, &cfg2, &in, &out);
    check(nearf(ctrl.pi_q.kp, old_kp_q, 1e-6f),
          "FocCtrl ignores gain changes without revision bump");

    integ_before = ctrl.pi_q.integ;
    cfg2.revision = cfg.revision + 1u;
    FocCtrl_Run(&ctrl, &cfg2, &in, &out);
    check(ctrl.applied_revision == cfg2.revision && nearf(ctrl.pi_q.kp, cfg2.kp_q, 1e-6f) &&
          nearf(ctrl.pi_q.ki, cfg2.ki_q, 1e-6f),
          "FocCtrl reloads gains when revision changes");
    check(integ_before > 1.0f && ctrl.pi_q.integ > 0.5f * integ_before,
          "Gain reload keeps accumulated integrator (no reset bump)");
}

static void test_snapshot(void)
{
    SrvSnapshot_t w;
    SrvSnapshot_t r;

    SrvSnapshot_Init();
    memset(&w, 0, sizeof(w));
    w.theta_elec_rad = 1.25f;
    w.id_a = -0.5f;
    w.iq_a = 4.75f;
    w.id_ref_a = 0.0f;
    w.iq_ref_a = 5.0f;
    w.vd_v = 1.5f;
    w.vq_v = 6.25f;
    w.duty[0] = 0.3f;
    w.duty[1] = 0.4f;
    w.duty[2] = 0.5f;
    w.vbus_v = 24.0f;
    w.tick_ms = 1234u;
    w.faults = 0u;
    w.enabled = 1u;
    w.state = 5u;
    SrvSnapshot_Write(&w);

    check(SrvSnapshot_Read(&r) && nearf(r.theta_elec_rad, 1.25f, 1e-7f) &&
          nearf(r.iq_a, 4.75f, 1e-7f) && nearf(r.duty[2], 0.5f, 1e-7f) &&
          r.tick_ms == 1234u && r.state == 5u,
          "Snapshot Read returns the last complete write");

    w.iq_a = -3.25f;
    w.tick_ms = 5678u;
    SrvSnapshot_Write(&w);
    check(SrvSnapshot_Read(&r) && nearf(r.iq_a, -3.25f, 1e-7f) && r.tick_ms == 5678u,
          "Snapshot overwrite is visible as a whole struct");

    SrvSnapshot_Write(0);
    check(SrvSnapshot_Read(&r) && r.tick_ms == 5678u && !SrvSnapshot_Read(0),
          "Null snapshot args are ignored/rejected safely");
}

int main(void)
{
    test_clarke_park();
    test_angle();
    test_circle_limit();
    test_svpwm();
    test_pi();
    test_config();
    test_param_service();
    test_foc_closed_loop();
    test_foc_hot_update();
    test_snapshot();

    printf("\n%d checks, %d failed\n", g_check, g_fail);
    return (g_fail == 0) ? 0 : 1;
}

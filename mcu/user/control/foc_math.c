#include "foc_math.h"

#include <math.h>

#define FOC_PI_F       3.14159265358979323846f
#define FOC_TWO_PI_F   6.28318530717958647692f
#define FOC_INV_SQRT3  0.57735026918962576451f
#define FOC_HALF_SQRT3 0.86602540378443864676f

static float foc_clamp(float x, float lo, float hi)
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

void Foc_SinCos(float theta_rad, float *s, float *c)
{
    if (s != 0)
    {
        *s = sinf(theta_rad);
    }
    if (c != 0)
    {
        *c = cosf(theta_rad);
    }
}

void Foc_Clarke(const FocAbc_t *i_abc, FocAlphaBeta_t *i_ab)
{
    if (i_abc == 0 || i_ab == 0)
    {
        return;
    }

    /* 等幅值：i_alpha = (2/3) * (ia - 0.5*ib - 0.5*ic) = (2ia - ib - ic)/3 */
    i_ab->alpha = (2.0f * i_abc->a - i_abc->b - i_abc->c) * (1.0f / 3.0f);
    /* i_beta = (2/3) * (sqrt(3)/2) * (ib - ic) = (ib - ic)/sqrt(3) */
    i_ab->beta  = (i_abc->b - i_abc->c) * FOC_INV_SQRT3;
}

void Foc_Park(const FocAlphaBeta_t *i_ab, float theta_elec_rad, FocDq_t *i_dq)
{
    float s;
    float c;

    if (i_ab == 0 || i_dq == 0)
    {
        return;
    }

    Foc_SinCos(theta_elec_rad, &s, &c);
    i_dq->d =  i_ab->alpha * c + i_ab->beta * s;
    i_dq->q = -i_ab->alpha * s + i_ab->beta * c;
}

void Foc_InvPark(const FocDq_t *v_dq, float theta_elec_rad, FocAlphaBeta_t *v_ab)
{
    float s;
    float c;

    if (v_dq == 0 || v_ab == 0)
    {
        return;
    }

    Foc_SinCos(theta_elec_rad, &s, &c);
    v_ab->alpha = v_dq->d * c - v_dq->q * s;
    v_ab->beta  = v_dq->d * s + v_dq->q * c;
}

float Foc_LimitVoltageCircle(float *vd, float *vq, float v_max)
{
    float vd0;
    float vq0;
    float mag2;
    float scale;

    if (vd == 0 || vq == 0)
    {
        return 0.0f;
    }
    if (v_max <= 0.0f)
    {
        *vd = 0.0f;
        *vq = 0.0f;
        return 0.0f;
    }

    vd0 = *vd;
    vq0 = *vq;
    mag2 = vd0 * vd0 + vq0 * vq0;
    if (mag2 <= v_max * v_max)
    {
        return 1.0f;
    }

    scale = v_max / sqrtf(mag2);
    *vd = vd0 * scale;
    *vq = vq0 * scale;
    return scale;
}

void Foc_Svpwm(const FocAlphaBeta_t *v_ab, float vbus, float duty[3])
{
    float va;
    float vb;
    float vc;
    float vmax;
    float vmin;
    float voff;

    if (duty == 0)
    {
        return;
    }

    if (v_ab == 0 || vbus <= 0.0f)
    {
        duty[0] = 0.5f;
        duty[1] = 0.5f;
        duty[2] = 0.5f;
        return;
    }

    /* 等幅值反 Clarke 得到三相相电压参考 */
    va = v_ab->alpha;
    vb = -0.5f * v_ab->alpha + FOC_HALF_SQRT3 * v_ab->beta;
    vc = -0.5f * v_ab->alpha - FOC_HALF_SQRT3 * v_ab->beta;

    /* 注入零序：voff = -(max + min) / 2，等效于七段式 SVPWM，线性区幅值 Vbus/sqrt(3) */
    vmax = va;
    if (vb > vmax)
    {
        vmax = vb;
    }
    if (vc > vmax)
    {
        vmax = vc;
    }
    vmin = va;
    if (vb < vmin)
    {
        vmin = vb;
    }
    if (vc < vmin)
    {
        vmin = vc;
    }
    voff = -0.5f * (vmax + vmin);

    duty[0] = foc_clamp(0.5f + (va + voff) / vbus, 0.0f, 1.0f);
    duty[1] = foc_clamp(0.5f + (vb + voff) / vbus, 0.0f, 1.0f);
    duty[2] = foc_clamp(0.5f + (vc + voff) / vbus, 0.0f, 1.0f);
}

float Foc_WrapAngle(float rad)
{
    float r = fmodf(rad, FOC_TWO_PI_F);
    if (r < 0.0f)
    {
        r += FOC_TWO_PI_F;
    }
    return r;
}

float Foc_GetElecAngle(float mech_rad, float pole_pairs, float theta_offset_rad)
{
    return Foc_WrapAngle(mech_rad * pole_pairs + theta_offset_rad);
}

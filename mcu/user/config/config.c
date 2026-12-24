#include "config.h"

#define CFG_PI_F 3.14159265358979323846f
#define CFG_TWO_PI (2.0f * CFG_PI_F)

static bool cfg_is_finite(float x)
{
    /* NaN 自身不等，Inf 的绝对值超限，两者都判为非法 */
    return (x == x) && (x <= 1.0e30f) && (x >= -1.0e30f);
}

void Cfg_LoadDefaults(CtlParams_t *p)
{
    float wc;

    if (p == 0)
    {
        return;
    }

    p->revision   = 0u;
    p->pole_pairs = MOTOR_POLE_PAIRS_DEFAULT;
    p->rs_ohm     = MOTOR_RS_OHM_DEFAULT;
    p->ld_h       = MOTOR_LD_H_DEFAULT;
    p->lq_h       = MOTOR_LQ_H_DEFAULT;
    p->flux_wb    = MOTOR_FLUX_WB_DEFAULT;

    wc = 2.0f * CFG_PI_F * CTRL_CURRENT_BW_HZ_DEFAULT;
    p->kp_d = p->ld_h * wc;
    p->ki_d = p->rs_ohm * wc;
    p->kp_q = p->lq_h * wc;
    p->ki_q = p->rs_ohm * wc;
    p->kaw_d = (p->kp_d > 0.0f) ? (p->ki_d / p->kp_d) : 0.0f;
    p->kaw_q = (p->kp_q > 0.0f) ? (p->ki_q / p->kp_q) : 0.0f;

    p->i_limit_a       = CTRL_I_LIMIT_A_DEFAULT;
    p->overcurrent_a   = CTRL_OVERCURRENT_A_DEFAULT;
    p->v_util          = CTRL_V_UTIL_DEFAULT;
    p->theta_offset_rad = CTRL_THETA_OFFSET_DEFAULT;
    p->vbus_min_v      = CTRL_VBUS_MIN_V_DEFAULT;
    p->vbus_max_v      = CTRL_VBUS_MAX_V_DEFAULT;
}

bool Cfg_Validate(const CtlParams_t *p)
{
    if (p == 0)
    {
        return false;
    }

    /* 先拦住 NaN/Inf，再做范围判断 */
    if (!cfg_is_finite(p->pole_pairs) || !cfg_is_finite(p->rs_ohm) ||
        !cfg_is_finite(p->ld_h) || !cfg_is_finite(p->lq_h) || !cfg_is_finite(p->flux_wb) ||
        !cfg_is_finite(p->kp_d) || !cfg_is_finite(p->ki_d) || !cfg_is_finite(p->kaw_d) ||
        !cfg_is_finite(p->kp_q) || !cfg_is_finite(p->ki_q) || !cfg_is_finite(p->kaw_q) ||
        !cfg_is_finite(p->i_limit_a) || !cfg_is_finite(p->overcurrent_a) ||
        !cfg_is_finite(p->v_util) || !cfg_is_finite(p->theta_offset_rad) ||
        !cfg_is_finite(p->vbus_min_v) || !cfg_is_finite(p->vbus_max_v))
    {
        return false;
    }

    if (p->pole_pairs < 0.5f || p->pole_pairs > 50.0f)
    {
        return false;
    }
    if (p->rs_ohm <= 0.0f || p->ld_h <= 0.0f || p->lq_h <= 0.0f || p->flux_wb < 0.0f)
    {
        return false;
    }
    if (p->kp_d < 0.0f || p->ki_d < 0.0f || p->kaw_d < 0.0f ||
        p->kp_q < 0.0f || p->ki_q < 0.0f || p->kaw_q < 0.0f)
    {
        return false;
    }
    if (p->i_limit_a <= 0.0f || p->overcurrent_a <= 0.0f || p->overcurrent_a < p->i_limit_a)
    {
        return false;
    }
    if (p->v_util <= 0.0f || p->v_util > 1.0f)
    {
        return false;
    }
    if (p->theta_offset_rad < -CFG_TWO_PI || p->theta_offset_rad > CFG_TWO_PI)
    {
        return false;
    }
    if (p->vbus_min_v <= 0.0f || p->vbus_max_v <= p->vbus_min_v)
    {
        return false;
    }

    return true;
}

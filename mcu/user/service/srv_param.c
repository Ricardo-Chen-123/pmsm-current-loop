#include "srv_param.h"

static CtlParams_t s_buf[2];
static volatile uint8_t s_active = 0u;

void SrvParam_Init(void)
{
    CtlParams_t defaults;

    Cfg_LoadDefaults(&defaults);
    s_buf[0] = defaults;
    s_buf[1] = defaults;
    s_active = 0u;
}

const CtlParams_t *SrvParam_GetActive(void)
{
    return &s_buf[s_active];
}

bool SrvParam_Update(const CtlParams_t *params)
{
    uint8_t next;

    if (!Cfg_Validate(params))
    {
        return false;
    }

    next = (uint8_t)(s_active ^ 1u);
    s_buf[next] = *params;
    s_active = next;
    return true;
}

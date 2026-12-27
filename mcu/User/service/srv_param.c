#include "srv_param.h"

static CtlParams_t s_buf[2];
static volatile uint8_t s_active = 0u;
static uint32_t s_serial = 0u;   /* 只在后台改，仅写进 buf 的 revision 字段 */

void SrvParam_Init(void)
{
    CtlParams_t defaults;

    Cfg_LoadDefaults(&defaults);
    s_buf[0] = defaults;
    s_buf[1] = defaults;
    s_active = 0u;
    s_serial = 0u;
}

const CtlParams_t *SrvParam_GetActive(void)
{
    return &s_buf[s_active];
}

uint32_t SrvParam_GetRevision(void)
{
    return s_buf[s_active].revision;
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
    s_serial++;
    s_buf[next].revision = (s_serial != 0u) ? s_serial : ++s_serial;   /* 回绕时跳过 0 */
    s_active = next;
    return true;
}

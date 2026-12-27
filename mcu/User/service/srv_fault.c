#include "srv_fault.h"
#include "hal_crit.h"
#include "hal_pwm.h"

static volatile uint32_t s_fault_bits = 0u;

void SrvFault_Init(void)
{
    uint32_t key;

    key = HalCrit_Enter();
    s_fault_bits = 0u;
    HalCrit_Exit(key);
    HalPwm_Enable(false);
}

void SrvFault_Set(uint32_t fault_bits)
{
    uint32_t key;

    if (fault_bits != 0u)
    {
        /* 中断里也可调用：|= 是读-改-写，与后台的 SrvFault_Clear 之间用临界区隔开，
         * 避免“后台刚清掉一位、中断同时置位”时互相覆盖丢故障。临界区内只做两件事：
         * 累积标志位 + 立即关 PWM，耗时固定且极短。 */
        key = HalCrit_Enter();
        s_fault_bits |= fault_bits;
        HalPwm_Enable(false);
        HalCrit_Exit(key);
    }
}

void SrvFault_Clear(uint32_t fault_bits)
{
    uint32_t key;

    key = HalCrit_Enter();
    s_fault_bits &= ~fault_bits;
    HalCrit_Exit(key);
}

uint32_t SrvFault_Get(void)
{
    return s_fault_bits;
}

bool SrvFault_Any(void)
{
    return (s_fault_bits != 0u);
}

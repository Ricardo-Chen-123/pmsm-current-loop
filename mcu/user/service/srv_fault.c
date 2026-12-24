#include "srv_fault.h"
#include "hal_pwm.h"

static volatile uint32_t s_fault_bits = 0u;

void SrvFault_Init(void)
{
    s_fault_bits = 0u;
    HalPwm_Enable(false);
}

void SrvFault_Set(uint32_t fault_bits)
{
    if (fault_bits != 0u)
    {
        s_fault_bits |= fault_bits;
        HalPwm_Enable(false);
    }
}

void SrvFault_Clear(uint32_t fault_bits)
{
    s_fault_bits &= ~fault_bits;
}

uint32_t SrvFault_Get(void)
{
    return s_fault_bits;
}

bool SrvFault_Any(void)
{
    return (s_fault_bits != 0u);
}

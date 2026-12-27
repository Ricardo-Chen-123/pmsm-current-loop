#include "hal_crit.h"
#include "bsp_crit.h"

uint32_t HalCrit_Enter(void)
{
    return BspCrit_Enter();
}

void HalCrit_Exit(uint32_t key)
{
    BspCrit_Exit(key);
}

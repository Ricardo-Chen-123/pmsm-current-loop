#include "hal_wdg.h"
#include "bsp_iwdg.h"

void HalWdg_Init(uint32_t timeout_ms)
{
    BspIwdg_Init(timeout_ms);
}

void HalWdg_Refresh(void)
{
    BspIwdg_Refresh();
}

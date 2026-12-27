#include "bsp_iwdg.h"

void BspIwdg_Init(uint32_t timeout_ms)
{
    (void)timeout_ms;
    /* TODO(P3): 计算 IWDG 预分频/重装值并启动；注意一旦启动只能复位解除 */
}

void BspIwdg_Refresh(void)
{
    /* TODO(P3): IWDG->KR = 0xAAAA; */
}

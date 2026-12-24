#include "bsp_crit.h"

#include "stm32f4xx.h"

uint32_t BspCrit_Enter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void BspCrit_Exit(uint32_t key)
{
    /* 写回进入前的 PRIMASK：若进入时中断本来就关着，退出后仍保持关着 */
    __set_PRIMASK(key);
}

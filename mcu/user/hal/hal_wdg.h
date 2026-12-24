#ifndef HAL_WDG_H
#define HAL_WDG_H

#include <stdint.h>

/* 看门狗抽象 */
void HalWdg_Init(uint32_t timeout_ms);
void HalWdg_Refresh(void);

#endif

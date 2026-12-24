#ifndef BSP_IWDG_H
#define BSP_IWDG_H

#include <stdint.h>

/* 独立看门狗（P0 为桩，未真正使能，避免联调初期反复复位） */
void BspIwdg_Init(uint32_t timeout_ms);
void BspIwdg_Refresh(void);

#endif

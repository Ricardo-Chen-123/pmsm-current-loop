#ifndef BSP_CRIT_H
#define BSP_CRIT_H

#include <stdint.h>

/*
 * Cortex-M 临界区：PRIMASK 保存/恢复。
 * 返回值为进入前的 PRIMASK，退出时原样写回。
 */
uint32_t BspCrit_Enter(void);
void BspCrit_Exit(uint32_t key);

#endif

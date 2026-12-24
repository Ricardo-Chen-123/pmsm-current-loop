#ifndef HAL_CRIT_H
#define HAL_CRIT_H

#include <stdint.h>

/*
 * 临界区抽象：用于保护“读-改-写”型的共享标志（如故障位图）。
 *   key = HalCrit_Enter();   // 保存当前中断屏蔽状态并关中断
 *   ... 极短的操作 ...
 *   HalCrit_Exit(key);       // 恢复进入前的中断屏蔽状态
 *
 * 约定：
 * - 只包几条指令的读改写，禁止在临界区内做发送、等待、长运算；
 * - 用保存/恢复 PRIMASK 的成对接口，而不是裸开/关中断，这样在中断里调用
 *   HalCrit_Exit 也不会把本该保持关中断的上下文意外打开；
 * - 可嵌套（进入两次得到两个 key，按相反顺序退出）。
 */

uint32_t HalCrit_Enter(void);
void HalCrit_Exit(uint32_t key);

#endif

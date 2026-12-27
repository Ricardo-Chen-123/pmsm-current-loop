#ifndef SRV_FAULT_H
#define SRV_FAULT_H

#include <stdint.h>
#include <stdbool.h>

/*
 * 故障管理：故障源按位锁存，任一位置位立即关断 PWM，
 * 需先清除故障源，再由状态机允许复位回到 IDLE。
 *
 * 中断安全约定：
 * - SrvFault_Set() 可以在中断或后台任意上下文调用（内部用 PRIMASK 临界区保护位图，
 *   并立即关 PWM）；
 * - SrvFault_Clear() 只应由后台在确认故障源消失后调用；
 * - SrvFault_Get()/Any() 是单字读取，无需加锁，中断里也可安全调用。
 */
typedef enum
{
    SRV_FAULT_NONE   = 0u,
    SRV_FAULT_HW_OCP = (1u << 0),   /* 硬件过流（TIM1 BKIN / 比较器） */
    SRV_FAULT_SW_OCP = (1u << 1),   /* 软件过流 */
    SRV_FAULT_OVP    = (1u << 2),   /* 母线过压 */
    SRV_FAULT_UVP    = (1u << 3),   /* 母线欠压 */
    SRV_FAULT_OTP    = (1u << 4),   /* 过温 */
    SRV_FAULT_ANGLE  = (1u << 5),   /* 角度采样异常 */
    SRV_FAULT_STALL  = (1u << 6),   /* 堵转/失速 */
    SRV_FAULT_WDG    = (1u << 7),   /* 看门狗 */
    SRV_FAULT_PARAM  = (1u << 8),   /* 参数非法 */
    SRV_FAULT_ALL    = 0x1FFu
} SrvFault_t;

void SrvFault_Init(void);
void SrvFault_Set(uint32_t fault_bits);     /* 置位并立即关 PWM，任意上下文可调（中断安全） */
void SrvFault_Clear(uint32_t fault_bits);   /* 清除指定位（仅后台；故障源确认消失后） */
uint32_t SrvFault_Get(void);
bool SrvFault_Any(void);

#endif

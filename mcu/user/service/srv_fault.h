#ifndef SRV_FAULT_H
#define SRV_FAULT_H

#include <stdint.h>
#include <stdbool.h>

/*
 * 故障管理：故障源按位锁存，任一位置位立即关断 PWM，
 * 需先清除故障源，再由状态机允许复位回到 IDLE。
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
void SrvFault_Set(uint32_t fault_bits);     /* 置位并立即关 PWM，可在中断中调用 */
void SrvFault_Clear(uint32_t fault_bits);   /* 清除指定位（故障源确认消失后） */
uint32_t SrvFault_Get(void);
bool SrvFault_Any(void);

#endif

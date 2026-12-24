#ifndef SRV_SNAPSHOT_H
#define SRV_SNAPSHOT_H

#include <stdint.h>
#include <stdbool.h>

/*
 * 控制快照（单向：控制中断写 → 后台读）。
 *
 * 用法：
 *   - TIM1 更新中断里 FocCtrl_Run() 算完后，把关心的量填进 SrvSnapshot_t，
 *     调用 SrvSnapshot_Write()（写方永不等待，不关中断）；
 *   - 主循环（上报 / VOFA+ / 上位机）调 SrvSnapshot_Read()，返回 true 得到一份
 *     同一控制周期内自洽的数据；若恰好撞上中断正在写，内部短暂重试，仍失败返回 false，
 *     调用方下个节拍再读即可。
 *
 * 实现是 seqlock：写方在拷贝前后各把序号加 1（写中为奇数、写完为偶数），
 * 读方先读序号、拷贝后在核对序号未变且为偶数。读方可能重试一次，写方从不阻塞。
 */
typedef struct
{
    float theta_elec_rad;
    float id_a;
    float iq_a;
    float id_ref_a;
    float iq_ref_a;
    float vd_v;
    float vq_v;
    float duty[3];
    float vbus_v;
    uint32_t tick_ms;       /* 产生该快照时的系统毫秒计数 */
    uint32_t faults;        /* 当时 SrvFault_Get() 的副本 */
    uint8_t enabled;
    uint8_t state;          /* AppState_t */
} SrvSnapshot_t;

void SrvSnapshot_Init(void);

/* 控制中断调用：发布一份完整快照（单写者） */
void SrvSnapshot_Write(const SrvSnapshot_t *s);

/* 后台调用：读取最近一份完整快照；读到撕裂数据时返回 false（不会给出半新半旧的字段） */
bool SrvSnapshot_Read(SrvSnapshot_t *out);

#endif

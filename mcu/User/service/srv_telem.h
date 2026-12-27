#ifndef SRV_TELEM_H
#define SRV_TELEM_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 上位机遥测与命令后台任务（主循环非阻塞轮询）：
 *   - 每次 Poll 从 BspUart_Read() 取字节，按 '\n' 组装命令行并交 SrvCmd_HandleLine()；
 *   - 按设定周期（默认 5 ms = 200 Hz）上报 6 通道：
 *       [iq_ref, iq, id, ia, ib, vbus]
 *     数据优先取自 SrvSnapshot_Read()（控制快照 seqlock），相电流/母线电压取自 HalSense；
 *     尚未接入 ADC/控制中断的量返回 NaN，绝不伪造波形数据；
 *   - 支持 JustFloat 二进制（6*4+4=28 字节，帧尾 00 00 80 7F）与 FireWater 文本 CSV 两种格式；
 *   - 发送前检查 TX 环形缓冲剩余空间，空间不足则整帧丢弃，绝不发出半帧破坏上位机帧同步。
 */
void SrvTelem_Init(void);
void SrvTelem_Poll(void);

void SrvTelem_SetBinary(bool binary);
bool SrvTelem_IsBinary(void);
void SrvTelem_SetPeriodMs(uint32_t period_ms);
uint32_t SrvTelem_GetPeriodMs(void);

/* 因 TX 缓冲不足被整帧丢弃的遥测帧计数 */
uint32_t SrvTelem_GetFrameDropCount(void);

#endif

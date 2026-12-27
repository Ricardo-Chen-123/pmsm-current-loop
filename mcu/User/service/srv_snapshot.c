#include "srv_snapshot.h"

#define SRV_SNAPSHOT_READ_RETRY 3u

/* 字节缓冲 + volatile 序号：按字节拷贝保证所有访问都是 volatile，
 * 编译器不得把“写数据”和“改序号”重排，这正是不用内存屏障也能成立 seqlock 的前提。
 * 单核 Cortex-M 上写出时被中断抢占也没关系：后台不写、中断不嵌套自己。 */
static volatile uint8_t s_buf[sizeof(SrvSnapshot_t)];
static volatile uint32_t s_seq = 0u;

void SrvSnapshot_Init(void)
{
    uint32_t i;

    s_seq = 0u;
    for (i = 0u; i < (uint32_t)sizeof(SrvSnapshot_t); i++)
    {
        s_buf[i] = 0u;
    }
}

void SrvSnapshot_Write(const SrvSnapshot_t *s)
{
    const uint8_t *src;
    uint32_t i;

    if (s == 0)
    {
        return;
    }

    src = (const uint8_t *)s;

    s_seq = s_seq + 1u;   /* 奇数：写入进行中，读方看到会跳过/重试 */
    for (i = 0u; i < (uint32_t)sizeof(SrvSnapshot_t); i++)
    {
        s_buf[i] = src[i];
    }
    s_seq = s_seq + 1u;   /* 偶数：本份快照完整可用 */
}

bool SrvSnapshot_Read(SrvSnapshot_t *out)
{
    uint8_t *dst;
    uint32_t i;
    uint32_t attempt;
    uint32_t s1;
    uint32_t s2;

    if (out == 0)
    {
        return false;
    }

    dst = (uint8_t *)out;

    for (attempt = 0u; attempt < SRV_SNAPSHOT_READ_RETRY; attempt++)
    {
        s1 = s_seq;
        if ((s1 & 1u) != 0u)
        {
            continue;   /* 正在写，重试 */
        }

        for (i = 0u; i < (uint32_t)sizeof(SrvSnapshot_t); i++)
        {
            dst[i] = s_buf[i];
        }

        s2 = s_seq;
        if (s1 == s2)
        {
            return true;   /* 拷贝期间序号没动过：数据一致 */
        }
    }

    return false;
}

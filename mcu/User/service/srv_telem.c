#include "srv_telem.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_sm.h"
#include "bsp_uart.h"
#include "hal_sense.h"
#include "hal_time.h"
#include "srv_cmd.h"
#include "srv_snapshot.h"

#define SRV_TELEM_LINE_CAP       128u
#define SRV_TELEM_RX_CHUNK       64u
#define SRV_TELEM_MAX_CHUNKS     4u      /* 单次 Poll 最多处理 256 字节 RX，避免命令洪峰饿死看门狗 */
#define SRV_TELEM_JF_FRAME_LEN   28u     /* 6*float32 + 4 字节帧尾 */
#define SRV_TELEM_DEFAULT_MS     5u      /* 默认 5 ms（200 Hz），与上位机默认档位一致 */

static bool s_binary = true;
static volatile uint32_t s_period_ms = SRV_TELEM_DEFAULT_MS;
static uint32_t s_last_tx_ms = 0u;
static uint32_t s_frame_drop = 0u;

static char s_line[SRV_TELEM_LINE_CAP];
static uint16_t s_line_len = 0u;
static bool s_line_overflow = false;

static void telem_write_str(const char *s, void *user)
{
    uint16_t len = 0u;

    (void)user;
    if (s == 0)
    {
        return;
    }
    while (s[len] != '\0' && len < 0xFFFFu)
    {
        len++;
    }
    if (BspUart_TxFree() >= len)
    {
        BspUart_SendBytes((const uint8_t *)s, len);
    }
}

void SrvTelem_Init(void)
{
    s_binary = true;
    s_period_ms = SRV_TELEM_DEFAULT_MS;
    s_last_tx_ms = HalTime_GetMs();
    s_frame_drop = 0u;
    s_line_len = 0u;
    s_line_overflow = false;
}

void SrvTelem_SetBinary(bool binary)
{
    s_binary = binary;
}

bool SrvTelem_IsBinary(void)
{
    return s_binary;
}

void SrvTelem_SetPeriodMs(uint32_t period_ms)
{
    if (period_ms > 10000u)
    {
        period_ms = 10000u;
    }
    s_period_ms = period_ms;
}

uint32_t SrvTelem_GetPeriodMs(void)
{
    return s_period_ms;
}

uint32_t SrvTelem_GetFrameDropCount(void)
{
    return s_frame_drop;
}

static void telem_feed_rx_byte(uint8_t b)
{
    if (b == (uint8_t)'\n' || b == (uint8_t)'\r')
    {
        if (s_line_overflow)
        {
            s_line_overflow = false;
            s_line_len = 0u;
            telem_write_str("ERR LINE_TOO_LONG\r\n", 0);
        }
        else if (s_line_len > 0u)
        {
            s_line[s_line_len] = '\0';
            s_line_len = 0u;
            SrvCmd_HandleLine(s_line, telem_write_str, 0);
        }
        else
        {
            s_line_len = 0u;
        }
    }
    else if (b >= 32u && b < 127u)
    {
        if (s_line_len < (SRV_TELEM_LINE_CAP - 1u))
        {
            s_line[s_line_len++] = (char)b;
        }
        else
        {
            s_line_overflow = true;
        }
    }
    else
    {
        /* 其余控制字符直接忽略，提高抗干扰能力 */
    }
}

static void telem_store_f32_le(uint8_t *dst, float v)
{
    uint32_t u = 0u;

    memcpy(&u, &v, 4u);
    dst[0] = (uint8_t)(u & 0xFFu);
    dst[1] = (uint8_t)((u >> 8) & 0xFFu);
    dst[2] = (uint8_t)((u >> 16) & 0xFFu);
    dst[3] = (uint8_t)((u >> 24) & 0xFFu);
}

static uint16_t telem_fmt_csv_val(char *dst, uint16_t pos, uint16_t cap, float v)
{
    int m;

    if (!isfinite(v))
    {
        if (pos + 4u < cap)
        {
            dst[pos] = 'n';
            dst[pos + 1u] = 'a';
            dst[pos + 2u] = 'n';
            return (uint16_t)(pos + 3u);
        }
        return pos;
    }

    m = snprintf(&dst[pos], (size_t)(cap - pos), "%.4g", (double)v);
    if (m <= 0 || m >= (int)(cap - pos))
    {
        return pos;
    }
    return (uint16_t)(pos + (uint16_t)m);
}

static void telem_send_frame(void)
{
    SrvSnapshot_t snap;
    float vals[6];
    float ia = NAN;
    float ib = NAN;
    float ic = 0.0f;
    float vbus = NAN;
    uint32_t i;

    memset(&snap, 0, sizeof(snap));
    (void)SrvSnapshot_Read(&snap);

    /* P3 电流环中断跑起来之前快照恒为初值：iq_ref 用状态机保存的参考值，便于联调给定链路 */
    if (snap.tick_ms == 0u)
    {
        vals[0] = App_Sm_GetIqRef();
    }
    else
    {
        vals[0] = snap.iq_ref_a;
    }
    vals[1] = snap.iq_a;
    vals[2] = snap.id_a;

    if (!HalSense_ReadCurrents(&ia, &ib, &ic))
    {
        ia = NAN;
        ib = NAN;
    }
    if (!HalSense_ReadVbus(&vbus))
    {
        vbus = NAN;
    }
    vals[3] = ia;
    vals[4] = ib;
    vals[5] = vbus;

    if (s_binary)
    {
        uint8_t frame[SRV_TELEM_JF_FRAME_LEN];

        for (i = 0u; i < 6u; i++)
        {
            telem_store_f32_le(&frame[4u * i], vals[i]);
        }
        frame[24] = 0x00u;
        frame[25] = 0x00u;
        frame[26] = 0x80u;
        frame[27] = 0x7Fu;

        if (BspUart_TxFree() >= SRV_TELEM_JF_FRAME_LEN)
        {
            BspUart_SendBytes(frame, SRV_TELEM_JF_FRAME_LEN);
        }
        else
        {
            s_frame_drop++;
        }
    }
    else
    {
        char txt[96];
        uint16_t pos = 0u;

        for (i = 0u; i < 6u; i++)
        {
            pos = telem_fmt_csv_val(txt, pos, sizeof(txt), vals[i]);
            if (i < 5u && pos + 2u < sizeof(txt))
            {
                txt[pos++] = ',';
            }
        }
        if (pos + 2u < sizeof(txt))
        {
            txt[pos++] = '\n';
            txt[pos] = '\0';
            if (BspUart_TxFree() >= pos)
            {
                BspUart_SendBytes((const uint8_t *)txt, pos);
            }
            else
            {
                s_frame_drop++;
            }
        }
    }
}

void SrvTelem_Poll(void)
{
    uint8_t chunk[SRV_TELEM_RX_CHUNK];
    uint32_t c;
    uint16_t n;
    uint16_t k;
    uint32_t now;
    uint32_t period;

    for (c = 0u; c < SRV_TELEM_MAX_CHUNKS; c++)
    {
        n = BspUart_Read(chunk, SRV_TELEM_RX_CHUNK);
        if (n == 0u)
        {
            break;
        }
        for (k = 0u; k < n; k++)
        {
            telem_feed_rx_byte(chunk[k]);
        }
    }

    period = s_period_ms;
    if (period == 0u)
    {
        s_last_tx_ms = HalTime_GetMs();
        return;
    }

    now = HalTime_GetMs();
    if ((uint32_t)(now - s_last_tx_ms) >= period)
    {
        s_last_tx_ms = now;   /* 以本次实际发送时刻为准，避免追赶式连发突发帧 */
        telem_send_frame();
    }
}

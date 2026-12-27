#include "srv_cmd.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_sm.h"
#include "config.h"
#include "srv_fault.h"
#include "srv_param.h"
#include "srv_report.h"
#include "srv_telem.h"

#define SRV_CMD_MAX_TOKENS  8
#define SRV_CMD_LINE_BUF    128
#define SRV_CMD_OUT_BUF     200

static bool cmd_ci_eq(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0')
    {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b))
        {
            return false;
        }
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static bool cmd_parse_float(const char *s, float *out)
{
    char *end = 0;
    float v;

    if (s == 0 || s[0] == '\0' || out == 0)
    {
        return false;
    }
    v = strtof(s, &end);
    if (end == s || end == 0 || *end != '\0')
    {
        return false;
    }
    /* 拒绝 NaN / Inf（部分平台 strtof 接受 "nan"/"inf" 字面量） */
    if (!isfinite(v))
    {
        return false;
    }
    *out = v;
    return true;
}

static void cmd_emit_param(SrvCmdWriteFn write_fn, void *user)
{
    const CtlParams_t *p = SrvParam_GetActive();
    char out[SRV_CMD_OUT_BUF];

    (void)snprintf(out, sizeof(out),
                   "PARAM Kp=%.6g Ki=%.6g Kpd=%.6g Kid=%.6g Ilim=%.6g iq_ref=%.6g rev=%lu\r\n",
                   (double)p->kp_q, (double)p->ki_q,
                   (double)p->kp_d, (double)p->ki_d,
                   (double)p->i_limit_a, (double)App_Sm_GetIqRef(),
                   (unsigned long)SrvParam_GetRevision());
    write_fn(out, user);
}

static void cmd_handle_set(int argc, char **argv, SrvCmdWriteFn write_fn, void *user)
{
    CtlParams_t p;
    float v;
    const char *name;
    bool known = true;

    (void)argc;
    if (argc < 3)
    {
        write_fn("ERR USAGE SET <Kp|Ki|Kpd|Kid|Ilim> <value>\r\n", user);
        return;
    }
    name = argv[1];
    if (!cmd_parse_float(argv[2], &v))
    {
        write_fn("ERR BAD_VALUE\r\n", user);
        return;
    }

    p = *SrvParam_GetActive();
    if (cmd_ci_eq(name, "Kp"))
    {
        p.kp_q = v;
    }
    else if (cmd_ci_eq(name, "Ki"))
    {
        p.ki_q = v;
    }
    else if (cmd_ci_eq(name, "Kpd"))
    {
        p.kp_d = v;
    }
    else if (cmd_ci_eq(name, "Kid"))
    {
        p.ki_d = v;
    }
    else if (cmd_ci_eq(name, "Ilim"))
    {
        p.i_limit_a = v;
    }
    else
    {
        known = false;
    }

    if (!known)
    {
        write_fn("ERR UNKNOWN_PARAM (use Kp/Ki/Kpd/Kid/Ilim)\r\n", user);
        return;
    }
    if (!SrvParam_Update(&p))
    {
        write_fn("ERR PARAM_RANGE (check non-negative PI and Ilim<=overcurrent)\r\n", user);
        return;
    }

    /* 限幅收紧后同步把当前 iq_ref 压到新限幅内 */
    App_Sm_SetIqRef(App_Sm_GetIqRef());
    cmd_emit_param(write_fn, user);
}

void SrvCmd_HandleLine(const char *line, SrvCmdWriteFn write_fn, void *user)
{
    char buf[SRV_CMD_LINE_BUF];
    char *argv[SRV_CMD_MAX_TOKENS];
    int argc = 0;
    char *s;
    char out[SRV_CMD_OUT_BUF];
    size_t n;

    if (line == 0 || write_fn == 0)
    {
        return;
    }

    n = strlen(line);
    if (n >= sizeof(buf))
    {
        write_fn("ERR LINE_TOO_LONG\r\n", user);
        return;
    }
    memcpy(buf, line, n + 1u);

    /* 去掉首尾空白与换行，再按空格/Tab 切 token */
    s = buf;
    while (*s != '\0' && isspace((unsigned char)*s))
    {
        s++;
    }
    while (argc < SRV_CMD_MAX_TOKENS && *s != '\0')
    {
        char *tok_start;
        while (*s != '\0' && isspace((unsigned char)*s))
        {
            s++;
        }
        if (*s == '\0')
        {
            break;
        }
        tok_start = s;
        while (*s != '\0' && !isspace((unsigned char)*s))
        {
            s++;
        }
        if (*s != '\0')
        {
            *s = '\0';
            s++;
        }
        argv[argc++] = tok_start;
    }

    if (argc == 0)
    {
        return;
    }

    if (cmd_ci_eq(argv[0], "PING"))
    {
        (void)snprintf(out, sizeof(out),
                       "PONG state=%s faults=0x%lX tlm_ms=%lu bin=%u iq_ref=%.6g\r\n",
                       SrvReport_StateName((uint8_t)App_Sm_GetState()),
                       (unsigned long)SrvFault_Get(),
                       (unsigned long)SrvTelem_GetPeriodMs(),
                       SrvTelem_IsBinary() ? 1u : 0u,
                       (double)App_Sm_GetIqRef());
        write_fn(out, user);
    }
    else if (cmd_ci_eq(argv[0], "START"))
    {
        App_Sm_RequestRun(true);
        write_fn("OK START\r\n", user);
    }
    else if (cmd_ci_eq(argv[0], "STOP"))
    {
        App_Sm_RequestRun(false);
        write_fn("OK STOP\r\n", user);
    }
    else if (cmd_ci_eq(argv[0], "CLRFLT") ||
             (cmd_ci_eq(argv[0], "FAULT") && argc >= 2 && cmd_ci_eq(argv[1], "CLR")))
    {
        /* 安全顺序：先撤运行请求（防清故障后自动重启），再清软件故障锁存并请求回 IDLE */
        App_Sm_RequestRun(false);
        SrvFault_Clear(SRV_FAULT_ALL);
        if (App_Sm_RequestFaultReset())
        {
            write_fn("OK FAULT_CLR state=IDLE\r\n", user);
        }
        else if (SrvFault_Any())
        {
            write_fn("ERR FAULT_ACTIVE\r\n", user);
        }
        else
        {
            write_fn("OK FAULT_NONE\r\n", user);
        }
    }
    else if (cmd_ci_eq(argv[0], "GETPARAM") ||
             (cmd_ci_eq(argv[0], "GET") && argc >= 2 && cmd_ci_eq(argv[1], "PARAM")) ||
             cmd_ci_eq(argv[0], "PARAM"))
    {
        cmd_emit_param(write_fn, user);
    }
    else if (cmd_ci_eq(argv[0], "SET"))
    {
        cmd_handle_set(argc, argv, write_fn, user);
    }
    else if (cmd_ci_eq(argv[0], "IQREF") || cmd_ci_eq(argv[0], "STEP"))
    {
        float v;
        if (argc < 2 || !cmd_parse_float(argv[1], &v))
        {
            write_fn("ERR BAD_VALUE (usage: IQREF <amps>)\r\n", user);
            return;
        }
        App_Sm_SetIqRef(v);
        (void)snprintf(out, sizeof(out), "OK iq_ref=%.6g\r\n", (double)App_Sm_GetIqRef());
        write_fn(out, user);
    }
    else if (cmd_ci_eq(argv[0], "BIN"))
    {
        if (argc < 2 || (argv[1][0] != '0' && argv[1][0] != '1') || argv[1][1] != '\0')
        {
            write_fn("ERR BAD_VALUE (usage: BIN 0|1)\r\n", user);
            return;
        }
        SrvTelem_SetBinary(argv[1][0] == '1');
        (void)snprintf(out, sizeof(out), "OK bin=%s\r\n", SrvTelem_IsBinary() ? "1" : "0");
        write_fn(out, user);
    }
    else if (cmd_ci_eq(argv[0], "TLM"))
    {
        char *end = 0;
        unsigned long ms;
        if (argc < 2 || argv[1][0] == '-' || argv[1][0] == '\0')
        {
            write_fn("ERR BAD_VALUE (usage: TLM <ms>, 0=off)\r\n", user);
            return;
        }
        ms = strtoul(argv[1], &end, 10);
        if (end == argv[1] || end == 0 || *end != '\0' || ms > 10000ul)
        {
            write_fn("ERR BAD_VALUE (TLM range 0..10000 ms)\r\n", user);
            return;
        }
        SrvTelem_SetPeriodMs((uint32_t)ms);
        (void)snprintf(out, sizeof(out), "OK tlm_ms=%lu\r\n",
                       (unsigned long)SrvTelem_GetPeriodMs());
        write_fn(out, user);
    }
    else if (cmd_ci_eq(argv[0], "SWEEP"))
    {
        write_fn("ERR SWEEP_NOT_IMPL (on-board DFT sweep planned for P4; use host Bode panel)\r\n", user);
    }
    else
    {
        (void)snprintf(out, sizeof(out), "ERR UNKNOWN_CMD %s\r\n", argv[0]);
        write_fn(out, user);
    }
}

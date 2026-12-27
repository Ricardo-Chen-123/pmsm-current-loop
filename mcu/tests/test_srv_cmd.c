/*
 * test_srv_cmd.c — 上位机串口命令解析器 PC 单元测试（纯 C，zig cc 直接编译）
 *
 * 链接真实的 srv_cmd.c + srv_param.c + config.c（含真实 Cfg_Validate 校验），
 * 对 App_Sm / SrvFault / SrvTelem 提供最小桩实现以验证交互语义与参数边界。
 *
 * 编译运行示例（仓库根目录 mcu/ 下）：
 *   zig cc -std=c99 -Wall -Wextra -Werror -IUser/config -IUser/app -IUser/service \
 *          tests/test_srv_cmd.c User/service/srv_cmd.c User/service/srv_param.c User/config/config.c \
 *          -o build/test_srv_cmd.exe
 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "app_sm.h"
#include "config.h"
#include "srv_cmd.h"
#include "srv_fault.h"
#include "srv_param.h"
#include "srv_telem.h"

/* ---- 测试桩状态 ---- */
static AppState_t s_test_state = APP_STATE_IDLE;
static float s_test_iq_ref = 0.0f;
static uint32_t s_test_faults = 0u;
static bool s_test_telem_bin = true;
static uint32_t s_test_telem_ms = 5u;
static bool s_test_fault_source_present = false;

void App_Sm_RequestRun(bool enable)
{
    if (s_test_state != APP_STATE_FAULT && s_test_state != APP_STATE_INIT)
    {
        s_test_state = enable ? APP_STATE_CLOSED_LOOP : APP_STATE_IDLE;
    }
}

bool App_Sm_RequestFaultReset(void)
{
    if (s_test_state != APP_STATE_FAULT || s_test_fault_source_present)
    {
        return false;
    }
    s_test_state = APP_STATE_IDLE;
    return true;
}

AppState_t App_Sm_GetState(void)
{
    return s_test_state;
}

void App_Sm_SetIqRef(float iq_ref_a)
{
    float lim = SrvParam_GetActive()->i_limit_a;
    if (!isfinite(iq_ref_a))
    {
        iq_ref_a = 0.0f;
    }
    if (iq_ref_a > lim)
    {
        iq_ref_a = lim;
    }
    else if (iq_ref_a < -lim)
    {
        iq_ref_a = -lim;
    }
    s_test_iq_ref = iq_ref_a;
}

float App_Sm_GetIqRef(void)
{
    return s_test_iq_ref;
}

void SrvFault_Init(void) { s_test_faults = 0u; s_test_fault_source_present = false; }
void SrvFault_Set(uint32_t b) { s_test_faults |= b; }
void SrvFault_Clear(uint32_t b)
{
    if (!s_test_fault_source_present)
    {
        s_test_faults &= ~b;
    }
}
uint32_t SrvFault_Get(void) { return s_test_faults; }
bool SrvFault_Any(void) { return s_test_faults != 0u; }

void SrvTelem_SetBinary(bool binary) { s_test_telem_bin = binary; }
bool SrvTelem_IsBinary(void) { return s_test_telem_bin; }
void SrvTelem_SetPeriodMs(uint32_t ms) { s_test_telem_ms = ms; }
uint32_t SrvTelem_GetPeriodMs(void) { return s_test_telem_ms; }
uint32_t SrvTelem_GetFrameDropCount(void) { return 0u; }

const char *SrvReport_StateName(uint8_t state)
{
    static const char *const names[] = {
        "INIT", "IDLE", "CALIB", "ALIGN", "OPEN_LOOP", "CLOSED_LOOP", "FAULT"
    };
    return (state < 7u) ? names[state] : "UNKNOWN";
}

/* ---- 回复捕获 ---- */
static char s_out[4096];
static size_t s_out_len = 0u;

static void capture_write(const char *s, void *user)
{
    size_t n;
    (void)user;
    n = strlen(s);
    assert(s_out_len + n + 1u < sizeof(s_out));
    memcpy(s_out + s_out_len, s, n + 1u);
    s_out_len += n;
}

static void clear_out(void)
{
    s_out_len = 0u;
    s_out[0] = '\0';
}

static void run_cmd(const char *line)
{
    clear_out();
    SrvCmd_HandleLine(line, capture_write, NULL);
}

static int tests_run = 0;

#define CHECK(cond) do { tests_run++; if (!(cond)) { \
    fprintf(stderr, "FAIL line %d: %s (last out: %s)\n", __LINE__, #cond, s_out); \
    return 1; } } while (0)

static bool near_eq(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

int main(void)
{
    SrvParam_Init();
    SrvFault_Init();

    /* 1. PING -> PONG 带状态与格式参数 */
    run_cmd("PING\r\n");
    CHECK(strstr(s_out, "PONG state=IDLE faults=0x0 tlm_ms=5 bin=1 iq_ref=0") != NULL);

    /* 2. START / STOP 状态请求 */
    run_cmd("START\n");
    CHECK(strstr(s_out, "OK START") != NULL && s_test_state == APP_STATE_CLOSED_LOOP);
    run_cmd("STOP");
    CHECK(strstr(s_out, "OK STOP") != NULL && s_test_state == APP_STATE_IDLE);

    /* 3. GET PARAM / SET Kp 正向后回读一致 */
    run_cmd("GET PARAM\r\n");
    CHECK(strncmp(s_out, "PARAM Kp=", 9) == 0);
    run_cmd("  set   kp   1.25  \r\n");
    CHECK(strstr(s_out, "PARAM ") == s_out);
    CHECK(strstr(s_out, "Kp=1.25") != NULL);
    CHECK(SrvParam_GetRevision() == 1u);

    /* 4. 非法 SET 全部被 Cfg_Validate 拒绝且不改变生效参数 */
    run_cmd("SET Kp -0.5");
    CHECK(strstr(s_out, "ERR PARAM_RANGE") != NULL);
    CHECK(SrvParam_GetRevision() == 1u);
    CHECK(near_eq(SrvParam_GetActive()->kp_q, 1.25f, 1e-6f));

    run_cmd("SET Kp nan");
    CHECK(strstr(s_out, "ERR BAD_VALUE") != NULL);
    run_cmd("SET Ki inf");
    CHECK(strstr(s_out, "ERR BAD_VALUE") != NULL);
    run_cmd("SET Ki abc");
    CHECK(strstr(s_out, "ERR BAD_VALUE") != NULL);
    run_cmd("SET Foo 1");
    CHECK(strstr(s_out, "ERR UNKNOWN_PARAM") != NULL);
    run_cmd("SET Kp");
    CHECK(strstr(s_out, "ERR USAGE") != NULL);

    /* 5. Ilim 超过过流阈值（默认 25A）拒绝；收紧 Ilim 会把 iq_ref 同步压回 */
    run_cmd("SET Ilim 30");
    CHECK(strstr(s_out, "ERR PARAM_RANGE") != NULL);
    run_cmd("IQREF 15");
    CHECK(strstr(s_out, "OK iq_ref=10") != NULL);   /* 默认 i_limit_a=10A 先限幅到 10A */
    run_cmd("SET Ilim 8");
    CHECK(strstr(s_out, "Ilim=8") != NULL && strstr(s_out, "iq_ref=8") != NULL);
    run_cmd("IQREF -20");
    CHECK(strstr(s_out, "OK iq_ref=-8") != NULL);
    run_cmd("IQREF 999");
    CHECK(strstr(s_out, "OK iq_ref=8") != NULL);
    run_cmd("STEP 1.5");
    CHECK(strstr(s_out, "OK iq_ref=1.5") != NULL);

    /* 6. BIN / TLM 切换与边界 */
    run_cmd("BIN 0");
    CHECK(strstr(s_out, "OK bin=0") != NULL && !SrvTelem_IsBinary());
    run_cmd("TLM 0");
    CHECK(strstr(s_out, "OK tlm_ms=0") != NULL && SrvTelem_GetPeriodMs() == 0u);
    run_cmd("TLM 1");
    CHECK(strstr(s_out, "OK tlm_ms=1") != NULL);
    run_cmd("TLM -5");
    CHECK(strstr(s_out, "ERR BAD_VALUE") != NULL);
    run_cmd("TLM 20000");
    CHECK(strstr(s_out, "ERR BAD_VALUE") != NULL);
    run_cmd("BIN 2");
    CHECK(strstr(s_out, "ERR BAD_VALUE") != NULL);
    run_cmd("BIN 1");
    CHECK(strstr(s_out, "OK bin=1") != NULL && SrvTelem_IsBinary());

    /* 7. SWEEP 明确回未实现，未知命令回 UNKNOWN_CMD，空行不回复 */
    run_cmd("SWEEP START 10 1000 10");
    CHECK(strstr(s_out, "ERR SWEEP_NOT_IMPL") != NULL);
    run_cmd("HELLO");
    CHECK(strstr(s_out, "ERR UNKNOWN_CMD HELLO") != NULL);
    run_cmd("   \r\n");
    CHECK(s_out_len == 0u);

    /* 8. 故障复位命令语义：故障源仍在则拒绝清除；故障消失后成功回 IDLE */
    s_test_state = APP_STATE_FAULT;
    s_test_faults = SRV_FAULT_SW_OCP;
    s_test_fault_source_present = true;
    run_cmd("FAULT CLR");
    CHECK(strstr(s_out, "ERR FAULT_ACTIVE") != NULL && s_test_state == APP_STATE_FAULT);
    s_test_fault_source_present = false;
    run_cmd("CLRFLT");
    CHECK(strstr(s_out, "OK FAULT_CLR state=IDLE") != NULL && s_test_state == APP_STATE_IDLE);
    run_cmd("PING");
    CHECK(strstr(s_out, "PONG state=IDLE faults=0x0") != NULL);

    printf("test_srv_cmd: ALL %d checks PASSED\n", tests_run);
    return 0;
}

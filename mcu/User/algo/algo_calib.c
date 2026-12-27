#include "algo_calib.h"

#define ALGO_CALIB_STUB_MS 20u

static uint16_t s_elapsed_ms = 0u;

void AlgoCalib_Init(void)
{
    s_elapsed_ms = 0u;
}

bool AlgoCalib_Tick1ms(const CtlParams_t *cfg)
{
    (void)cfg;

    if (s_elapsed_ms < ALGO_CALIB_STUB_MS)
    {
        s_elapsed_ms++;
    }

    /* TODO(P4): 依次执行零漂采样、角度零位、R/L 辨识，结果经 SrvParam_Update 提交 */
    return (s_elapsed_ms >= ALGO_CALIB_STUB_MS);
}

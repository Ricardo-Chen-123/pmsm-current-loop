#include "app_sched.h"

#include <stddef.h>
#include <stdint.h>

#include "algo_adaptive.h"
#include "algo_selftest.h"
#include "app_sm.h"
#include "hal_time.h"
#include "srv_param.h"

typedef void (*AppTaskFn_t)(void);

typedef struct
{
    uint32_t period_ms;
    uint32_t last_ms;
    AppTaskFn_t fn;
} AppTask_t;

static void app_task_adaptive(void)
{
    AlgoAdaptive_Tick(SrvParam_GetActive());
}

static AppTask_t s_tasks[] =
{
    { 1u,   0u, App_Sm_Tick1ms },
    { 100u, 0u, app_task_adaptive },
    { 100u, 0u, AlgoSelfTest_Tick }
};

void App_Sched_Init(void)
{
    uint32_t now = HalTime_GetMs();
    uint32_t i;

    for (i = 0u; i < (uint32_t)(sizeof(s_tasks) / sizeof(s_tasks[0])); i++)
    {
        s_tasks[i].last_ms = now;
    }
}

void App_Sched_Run(void)
{
    uint32_t now = HalTime_GetMs();
    uint32_t i;

    for (i = 0u; i < (uint32_t)(sizeof(s_tasks) / sizeof(s_tasks[0])); i++)
    {
        AppTask_t *t = &s_tasks[i];
        if ((uint32_t)(now - t->last_ms) >= t->period_ms)
        {
            t->last_ms = now;
            t->fn();
        }
    }
}

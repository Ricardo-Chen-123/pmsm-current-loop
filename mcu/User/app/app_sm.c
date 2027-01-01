#include "app_sm.h"

#include "foc_ctrl.h"
#include "hal_pwm.h"
#include "srv_fault.h"
#include "srv_param.h"
#include "srv_report.h"

#define APP_ALIGN_TIME_MS       200u    /* 预定位占位时长 */
#define APP_OPEN_LOOP_TIME_MS   100u    /* 开环占位时长 */
#define APP_ADC_CHECK_TIME_MS   50u     /* ADC 零偏自检窗口（P1 不放在线参数地图辨识） */
#define APP_ADC_CHECK_TIME_MS   50u     /* ADC 零偏自检窗口（P1 不放在线参数地图辨识） */

static AppState_t s_state = APP_STATE_INIT;
static bool s_run_request = false;
static uint32_t s_state_ms = 0u;
static float s_iq_ref_a = 0.0f;
static FocCtrl_t s_foc;

static void app_state_enter(AppState_t next)
{
    s_state = next;
    s_state_ms = 0u;

    /* 默认所有状态入口先关 PWM，只有真正的闭环运行状态才允许打开输出 */
    HalPwm_Enable(false);

    switch (next)
    {
    case APP_STATE_INIT:
        s_run_request = false;
        break;

    case APP_STATE_IDLE:
        s_run_request = false;
        s_iq_ref_a = 0.0f;
        break;

    case APP_STATE_CALIB:
        FocCtrl_Reset(&s_foc);
        break;

    case APP_STATE_FAULT:
        s_run_request = false;
        break;

    default:
        break;
    }

    SrvReport_State((uint8_t)next);
}

void App_Sm_Init(void)
{
    s_run_request = false;
    s_state_ms = 0u;
    s_iq_ref_a = 0.0f;
    FocCtrl_Init(&s_foc, SrvParam_GetActive());
    app_state_enter(APP_STATE_INIT);
}

void App_Sm_Tick1ms(void)
{
    /* 故障最高优先：任意运行状态检测到故障立即进入 FAULT */
    if (s_state != APP_STATE_INIT && s_state != APP_STATE_FAULT)
    {
        if (SrvFault_Any())
        {
            app_state_enter(APP_STATE_FAULT);
            return;
        }
    }

    s_state_ms++;

    switch (s_state)
    {
    case APP_STATE_INIT:
        app_state_enter(APP_STATE_IDLE);
        break;

    case APP_STATE_IDLE:
        if (s_run_request && !SrvFault_Any())
        {
            app_state_enter(APP_STATE_CALIB);
        }
        break;

    case APP_STATE_CALIB:
        /* P1 已删除在线 R(T)/L(I)/psi 参数地图标定；此状态保留枚举编号兼容遥测，
         * 暂作 ADC 零偏自检占位窗口，G4 注入组 ADC 接入后在此读取真实零偏均值 */
        if (s_state_ms >= APP_ADC_CHECK_TIME_MS)
        {
            app_state_enter(APP_STATE_ALIGN);
        }
        break;

    case APP_STATE_ALIGN:
        /* TODO(P2): 有编码器时做零位标定/对齐；无位置传感器时用强拖预定位 */
        if (s_state_ms >= APP_ALIGN_TIME_MS)
        {
            app_state_enter(APP_STATE_OPEN_LOOP);
        }
        break;

    case APP_STATE_OPEN_LOOP:
        /* TODO(P2): V/f 开环驱动，确认 PWM、采样、角度读数正常后切闭环 */
        if (s_state_ms >= APP_OPEN_LOOP_TIME_MS)
        {
            app_state_enter(APP_STATE_CLOSED_LOOP);
        }
        break;

    case APP_STATE_CLOSED_LOOP:
        /* TODO(P3): FocCtrl_Run 由 TIM1 更新中断执行；此处只做慢速监控：
         *   过流/过压/欠压/角度有效性检查，异常通过 SrvFault_Set 上报 */
        break;

    case APP_STATE_FAULT:
    default:
        break;
    }
}

void App_Sm_RequestRun(bool enable)
{
    if (s_state == APP_STATE_FAULT || s_state == APP_STATE_INIT)
    {
        return;
    }

    if (enable)
    {
        s_run_request = true;
        return;
    }

    s_run_request = false;
    if (s_state == APP_STATE_CALIB || s_state == APP_STATE_ALIGN ||
        s_state == APP_STATE_OPEN_LOOP || s_state == APP_STATE_CLOSED_LOOP)
    {
        app_state_enter(APP_STATE_IDLE);
    }
}

bool App_Sm_RequestFaultReset(void)
{
    if (s_state != APP_STATE_FAULT)
    {
        return false;
    }
    if (SrvFault_Any())
    {
        return false;
    }

    app_state_enter(APP_STATE_IDLE);
    return true;
}

AppState_t App_Sm_GetState(void)
{
    return s_state;
}

void App_Sm_SetIqRef(float iq_ref_a)
{
    float lim = SrvParam_GetActive()->i_limit_a;

    if (iq_ref_a != iq_ref_a)
    {
        iq_ref_a = 0.0f;
    }
    if (lim > 0.0f)
    {
        if (iq_ref_a > lim)
        {
            iq_ref_a = lim;
        }
        else if (iq_ref_a < -lim)
        {
            iq_ref_a = -lim;
        }
    }
    s_iq_ref_a = iq_ref_a;
}

float App_Sm_GetIqRef(void)
{
    return s_iq_ref_a;
}

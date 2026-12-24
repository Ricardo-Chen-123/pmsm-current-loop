#include "PID.h"


void PID_INIT(PID_TYPE *pid, float p, float i, float d) {
    pid->p         = p;
    pid->i         = i;
    pid->d         = d;   /* [新增] D 项 */

    pid->target      = 0;
    pid->lastTarget  = 0;
    pid->feedback    = 0;
    pid->error       = 0;
    pid->lastError   = 0;
    pid->lastLastError = 0;   /* [新增] */
    pid->output_P    = 0;
    pid->output_I    = 0;
	  pid->output_D    = 0;
    pid->output      = 0;
    pid->lastOutput  = 0;
}

float PID_Increment_CALCULATE(PID_TYPE *pid, float target, float feedback) {
    pid->target   = target;
    pid->feedback = feedback;

    pid->lastOutput = pid->output;

    pid->error = pid->target - pid->feedback;

    /* [新增] 增量式 D 项：d * (e(k) - 2e(k-1) + e(k-2))，即对误差变化率再做差 */
    pid->output += (pid->p + pid->i) * pid->error - pid->p * pid->lastError
                   + pid->d * (pid->error - 2.0f * pid->lastError + pid->lastLastError);

    if (pid->output > pid->lastOutput + PID_OUT_STEP) pid->output = pid->lastOutput + PID_OUT_STEP;
    if (pid->output < pid->lastOutput - PID_OUT_STEP) pid->output = pid->lastOutput - PID_OUT_STEP;

    if (pid->output >  PID_OUT_MAX) pid->output =  PID_OUT_MAX;
    if (pid->output < -PID_OUT_MAX) pid->output = -PID_OUT_MAX;

    /* [新增] 静止泄放：目标≈0 且反馈≈0 时，把残余输出每拍乘 0.9 往 0 收。
       增量式在 e=0 时 Δu=0，松杆后会留下上一次的电流（如 cur:-268）一直给电调，
       造成静止嗡嗡/发热/轻抖；衰减约 100 ms 后可基本归零。 */
    if (pid->target > -0.5f && pid->target < 0.5f &&
        pid->feedback > -5.0f && pid->feedback < 5.0f)
    {
        pid->output *= 0.9f;
    }

    pid->lastLastError = pid->lastError;   /* [新增] */
    pid->lastError = pid->error;

    return pid->output;
}

#ifndef SRV_PARAM_H
#define SRV_PARAM_H

#include <stdbool.h>
#include "config.h"

/*
 * 运行参数管理（双缓冲）：
 *   - 控制中断/控制算法只读 SrvParam_GetActive() 返回的指针；
 *   - 后台修改参数时先拷贝到本地 CtlParams_t，改完调用 SrvParam_Update()；
 *   - Update 先做合法性校验，再写入非活动缓冲区并原子切换索引，
 *     控制中断下一周期起使用新参数，不会读到一半新一半旧的数据。
 */
void SrvParam_Init(void);
const CtlParams_t *SrvParam_GetActive(void);
bool SrvParam_Update(const CtlParams_t *params);

#endif

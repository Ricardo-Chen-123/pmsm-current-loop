#ifndef APP_ENTRY_H
#define APP_ENTRY_H

/*
 * 应用启动与后台循环入口（由 CubeMX main.c 的 USER CODE 区调用）。
 * 这样 CubeMX 重新生成 main.c 时只保留两行钩子，其余 USER CODE 区之外的代码不被我们改动。
 */
void App_Boot(void);
void App_LoopStep(void);

#endif

#ifndef APP_SCHED_H
#define APP_SCHED_H

/*
 * 前后台协作式调度（只在主循环中运行，不在中断里调用）：
 * 各任务按周期非阻塞执行，适合状态机、标定、上报等慢任务。
 * 高实时性的电流环放在 TIM1 更新中断中，不经过本调度器。
 */
void App_Sched_Init(void);
void App_Sched_Run(void);

#endif

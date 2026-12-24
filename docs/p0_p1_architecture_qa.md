# P0/P1 架构四道练习题 · 参考答案

对应 `mcu/user/` 七层固件。先自己动手答，再对照；答案不只给结论，也给"为什么这样设计"和可自查的代码位置。

---

## 题 1：加一个 10 ms 后台任务，要改哪里？为什么不用管 `last_ms`？

只改 `user/app/app_sched.c`：

1. 写一个无参函数（只做毫秒级的事、不阻塞、不等待硬件标志），例如：
   ```c
   static void app_task_10ms(void)
   {
       /* 例如：读一次快照做统计，或轮询某个慢标志 */
   }
   ```
2. 在 `s_tasks[]` 表里加一行：
   ```c
   { 10u, 0u, app_task_10ms },
   ```

**为什么不用自己初始化 `last_ms`**：`App_Sched_Init()` 里有一个循环，把表里**每一项**的 `last_ms` 都置成当前 `HalTime_GetMs()`，以后新增任务自动被覆盖。

**设计要点**：
- 调度表是数据驱动的：加任务只改表，不改调度器代码。
- 判断写成 `(uint32_t)(now - t->last_ms) >= t->period_ms`，依赖无符号回绕。不要改成 `now >= last_ms + period`，否则 49 天后计数器溢出会漏跑。
- 协作式调度的代价：任务不可抢占，一个 10 ms 任务的**最坏触发延迟 = 其它任务单次执行耗时的最大值**。所以算法/上报里的阻塞发送、长循环不能放进来；电流环绝不能放进来。

---

## 题 2：让 `SrvParam_Update()` 后新的 `kp_q/ki_q` 在线生效，要动哪几个文件？为什么后台不能直接改 `PiCtrl_t`？

**改动链路**（现在源码里已经按这个方案实现）：

1. `config/config.h`：`CtlParams_t` 加版本号字段 `uint32_t revision`；
   `config/config.c`：`Cfg_LoadDefaults()` 里 `revision = 0`。
2. `service/srv_param.c`：`SrvParam_Update()` 校验通过、把参数拷进非活动 buf 之后，`s_serial++`，把序号写进 `s_buf[next].revision`，再切 `s_active`。
3. `control/pi.c`：新增 `Pi_SetGains()`——更新 `kp/ki/kaw/dt/out_limit`，但**保留** `integ/out`，只把它们压进新的限幅。
4. `control/foc_ctrl.c`：`FocCtrl_t` 加 `applied_revision`；`FocCtrl_Run()` 一进来就比较
   `c->applied_revision != cfg->revision`，不等就重装 d/q 两个 PI 并更新字段。
   `FocCtrl_Init()` 要同步记录 `applied_revision = cfg->revision`，否则初始化后第一拍会误判。
5. 调用点不用改：只要中断里传的是 `SrvParam_GetActive()` 这个指针，"下一个控制周期自动生效"就成立了。

**为什么后台不能直接改 `PiCtrl_t`**：
- `Pi_Calc()` 正在中断里读 `kp/ki/kaw/out_limit/integ/out`。后台在拷贝结构体中途被中断打断，就会出现"新 kp + 旧 ki"或半个积分器，属于数据撕裂；即便只改一个 float，也不能保证同一控制周期内 d 轴已换、q 轴没换是"整体"生效。
- `integ` 是控制器内部状态。外部改它等于在闭环中途人为注入扰动，还容易和中断里的 `+=` 抢写（读改写丢更新）。
- 控制参数只能在**周期边界**整体切换。比较 `revision` + `Pi_SetGains` 把"整体切换"和"保留积分器"两件事都放进了中断自己手里，不需要关中断，也不会有半更新。

**容易漏的两点**：
- 直接改 `cfg` 里 `kp` 而不 bump `revision` 是无效的（单测 `FocCtrl ignores gain changes without revision bump` 就在守这条）。
- 改 `Pi_SetGains` 后别忘了把 `integ` 压进新限幅；如果新 `out_limit` 比当前积分小，不压会导致限幅失效。

---

## 题 3：`App_Sm_RequestRun(false)` 为什么只对"运行中的状态"才 `enter(IDLE)`？

看 `app_sm.c` 的 `App_Sm_RequestRun()`：先检查 `FAULT/INIT` 直接拒绝，关闭时只有状态是 `CALIB/ALIGN/OPEN_LOOP/CLOSED_LOOP` 才 `app_state_enter(IDLE)`。

如果无条件 `app_state_enter(APP_STATE_IDLE)`：
- **在 `FAULT` 下**：会把锁存的故障状态直接改回 IDLE，绕过 `App_Sm_RequestFaultReset()` 要求的"故障位已清除"条件。虽然故障位还在、下一个 1 ms tick 又会回 `FAULT`，但中间出现状态抖动；更糟的是操作者收到"已停止"的假象，且如果这期间清了故障位，就可能直接从 FAULT 溜回运行。
- **在 `INIT` 下**：还没初始化完就被外部请求拉到 IDLE，后续初始化语义被打乱。
- `RequestRun(false)` 的语义只是"停止当前运行"，不是"复位故障/跳过初始化"。这两种权限不应该合并到一个接口里：一个不检查条件的 stop 接口会让状态机边界形同虚设。

---

## 题 4：`FocCtrl_Run()` 在 `enable == 0` 时为什么既 `FocCtrl_Reset()` 又输出 50% 占空比？

两件事分别管"算法状态"和"功率级安全"，缺一不可：

- **`FocCtrl_Reset()` 清积分器/输出**：闭环运行时积分器里攒着电压（比如 5~10 V）。如果下次使能时不清零，第一拍输出 = kp·e + 旧积分，给定电流还没建立就先把电压打出去，产生电流冲击和转矩抖一下。关断时清零，下次使能才是从零积分起步（无扰启动）。
- **50% 占空比对应零电压矢量**：三相上桥占空比相等 → 三相端电压相等 → 线电压全为 0，电机不受力。这样即使硬件上 MOE 还没来得及关，或者以后在某些调试模式下只关闭环不关 PWM，定子也不会被加直流电压、不会制动发热。
- 真正的关断由 `HalPwm_Enable(false)` 撤 MOE 完成。算法给"安全的占空比"、驱动层撤"输出使能"，是两层防护，不能互相替代；状态机在进入任何状态时默认先关 PWM（`app_state_enter()` 开头），也属于这一层保护。

---

## 延伸：这三项机制在 P2/P3 怎么接

1. **TIM1 更新中断**里按顺序：读采样/角度 → 填 `FocInput_t` → `FocCtrl_Run(&s_foc, SrvParam_GetActive(), &in, &out)` → `HalPwm_SetDuty(out.duty[0..2])` → 把 `out` 的关键量拷进 `SrvSnapshot_t` 调 `SrvSnapshot_Write()`。
2. 过流检测在中断里调 `SrvFault_Set(SRV_FAULT_SW_OCP)`；后台 1 ms 任务看到 `SrvFault_Any()` 进 `FAULT`；确认故障源消失后调 `SrvFault_Clear()`，再 `App_Sm_RequestFaultReset()`。
3. 后台 VOFA+/上位机周期任务只调 `SrvSnapshot_Read()`，读失败（返回 false）就跳过本次上报，不忙等、不关中断。

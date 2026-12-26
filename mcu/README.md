# user/ — STM32F427 单电机 PMSM 电流环固件（分层架构）

裸机 StdPeriph 工程（AC5 / C99 / 硬浮点 FPU）。按 `app / service / control / algo / hal / bsp / config` 七层组织，
当前为 **P0+P1 完成 + P2 PWM 驱动草案**：七层目录、配置、调度器、状态机、HAL 接口、控制数学层、
在线改参/中断安全故障/控制快照三项机制已完成并 PC 对拍；
TIM1 互补 PWM 已写寄存器配置（未经上板验证），ADC/编码器驱动与电流环中断待接入。

理论学习/自验清单见 [`../docs/current_loop_theory_map.md`](../docs/current_loop_theory_map.md)（五张考卷），
阶段排期与决策点见 [`../docs/roadmap.md`](../docs/roadmap.md)。

## 分层与依赖方向

```
app/       状态机、时间片调度、main（只依赖 service / control / algo / hal）
service/   参数双缓冲、故障管理、调试上报
control/   FOC 纯算法：Clarke/Park/InvPark/SVPWM、位置式 PI、电流环总入口
algo/      自标定 / 自适应 / 自验证（P4，当前占位）
hal/       外设抽象：PWM、采样、角度、通信、时基、看门狗
bsp/       ST StdPeriph 实现与硬件接口桩
config/    板级/电机/控制默认参数 + 运行时参数结构体 + 校验
```

依赖只允许向下调用；`control/`、`algo/`、`config/` 不包含 `stm32f4xx.h`，可在 PC 上直接编译单测。

## 执行域

| 域 | 节拍 | 跑什么 |
|---|---|---|
| 硬实时中断 | TIM1 更新中断 10 kHz（P2 接入） | 采样 → `FocCtrl_Run()` → 占空比，固定一条路径 |
| 后台 | 主循环 + 1 ms SysTick | `app_sched` 协作调度：状态机 1 ms、自适应/自验证 100 ms、调参、上报 |

## 目录与文件

| 路径 | 作用 |
|---|---|
| `config/board_config.h` | 时钟（180 MHz）、控制/后台频率、死区等板级常量 |
| `config/motor_config.h` | 电机默认参数（M3508：7 对极、10 A 额定；R/L/ψ 为待标定占位值） |
| `config/ctrl_config.h` | 电流环默认带宽、电流限幅、电压利用率、母线阈值 |
| `config/config.h/.c` | `CtlParams_t`（含 `revision` 参数版本号）、`Cfg_LoadDefaults()`（带宽法生成 PI 增益）、`Cfg_Validate()` |
| `control/foc_math.h/.c` | 等幅值 Clarke / Park / 反 Park / 电压圆限幅 / min-max SVPWM / 角度归一化 |
| `control/pi.h/.c` | 位置式 PI：输出限幅 + 反算抗饱和（`kaw`）、`Pi_Track()` 无扰切换、`Pi_SetGains()` 运行时无扰改增益 |
| `control/foc_ctrl.h/.c` | `FocCtrl_Run()`：Clarke→Park→d/q PI→圆限幅→反 Park→SVPWM；每周期开头比对 `cfg->revision`，变化时重装增益 |
| `hal/`（`hal_pwm`、`hal_sense`、`hal_angle`、`hal_comm`、`hal_crit`、`hal_time`、`hal_wdg`） | 薄封装，上层只认 HAL 接口；`hal_crit` 为临界区成对接口 |
| `bsp/bsp_uart.c/.h` | USART2（PD5/PD6，115200）调试串口，阻塞发送 |
| `bsp/bsp_tick.c/.h` | 1 ms SysTick 时基 `BspTick_GetMs()` |
| `bsp/bsp_can.c/.h` | CAN1（PD0/PD1，1 Mbps）与 C620 回传解析（`motor_angle/rpm/cur[4]`），当前保留备用（GBK 编码） |
| `bsp/bsp_crit.c/.h` | PRIMASK 保存/恢复的临界区实现（`HalCrit_Enter/Exit` 的落地） |
| `bsp/bsp_irq.c` | 内核异常处理 |
| `bsp/bsp_pwm.c/.h` | **P2 草案**：TIM1 中心对齐三相互补 PWM、死区、CCR 预装载；引脚/死区/ARR 在 `board_config.h`；未开更新中断与 BKIN |
| `bsp/`（`bsp_adc`、`bsp_encoder`、`bsp_iwdg`） | **接口桩**：能编译、可调用，不操作硬件；P2/P3 填实现 |
| `service/srv_param.c/.h` | 参数双缓冲：后台改本地副本 → 校验 → 写非活动 buf → `revision` 自增并切索引 |
| `service/srv_fault.c/.h` | 故障位锁存；`SrvFault_Set()` 在 PRIMASK 临界区内置位并立即关 PWM，中断/后台均可调用 |
| `service/srv_snapshot.c/.h` | 控制快照 seqlock 双缓冲：控制中断 `Write`，后台 `Read`（撞上写入时返回 false，不下发撕裂数据） |
| `service/srv_report.c/.h` | 串口文本上报（boot、状态切换） |
| `algo/`（`algo_calib`、`algo_adaptive`、`algo_selftest`） | 自标定/自适应/自验证占位模块（P4） |
| `app/app_sm.c/.h` | 状态机：`INIT→IDLE→CALIB→ALIGN→OPEN_LOOP→CLOSED_LOOP`，故障→`FAULT` |
| `app/app_sched.c/.h` | 协作式周期调度器（只在主循环运行） |
| `app/main.c` | 启动顺序与主循环，不放业务逻辑 |

## 当前状态说明（P0+P1 + P2 草案）

- 上电流程：`BOOT OK` → 时钟/串口/PWM/采样/角度/看门狗初始化 → 参数/故障/快照初始化 → 状态机 `INIT` → 1 ms 后 `IDLE`（PWM 关闭）。
- 目前**没有使能命令入口**，实际运行会停在 `IDLE`；`CALIB`（20 ms）、`ALIGN`（200 ms）、`OPEN_LOOP`（100 ms）是占位流程，`CLOSED_LOOP` 尚未接 TIM1 中断，均在 P2/P3 替换。
- 在线改参：`SrvParam_Update()` 成功后 `revision` 自增；`FocCtrl_Run()` 下个周期开头发现 `applied_revision` 变化即用 `Pi_SetGains()` 重装增益（保留积分器）；
  改 `pole_pairs`、`v_util`、`i_limit_a`、`theta_offset_rad` 等每周期直接读的字段随指针切换即生效。
- 故障：`SrvFault_Set()` 可在中断中调用；位图读改写在 PRIMASK 临界区内完成，`SrvFault_Clear()` 仅后台调用。
- 快照：`SrvSnapshot_Write()` 留给 TIM1 中断在 `FocCtrl_Run()` 之后调用，后台用 `SrvSnapshot_Read()` 取。
- `FocCtrl_Run()` 已通过 PC 闭环对拍（RL 对象 5 A iq 阶跃），但未在板端调度。
- `bsp_pwm` 已写 TIM1 寄存器配置但**上板前必须先核对**：引脚映射、`board_config.h` 电压/死区、以及用示波器确认中心对齐下 RCR 值对应的更新事件频率；
  若上板发现 UEV 频率差 2 倍，改 `TIM_RepetitionCounter` 与 `BOARD_TIM1_ARR` 的约定即可。
- Keil 已验证 0 Error / 0 Warning，编译使用硬件 FPU 指令（`__hardfp_*` / `VLDR/VMUL`）。

## 单位约定

电流 A、电压 V、占空比 0..1、角度机械角/电角度均 rad（归一化到 `[0, 2π)`）、角速度 rad/s、电感 H、电阻 Ω、磁链 Wb。
SVPWM 线性区相电压幅值 `Vbus/√3`，圆限幅取 `v_util * Vbus / √3`。

## PC 单测

`tests/test_foc_math.c`（不在 Keil 工程内），从工程根目录执行：

```bash
zig cc -std=c99 -Wall -Wextra -O2 -Iuser/config -Iuser/control -Iuser/service \
  tests/test_foc_math.c user/config/config.c user/control/foc_math.c \
  user/control/pi.c user/control/foc_ctrl.c user/service/srv_param.c \
  user/service/srv_snapshot.c -lm -o tests/out/test_foc_math.exe
tests/out/test_foc_math.exe
```

覆盖（42 项）：Clarke 等幅值/零序抑制、Park/InvPark 互逆、角度归一化、圆限幅、SVPWM（零矢量、线性极限、12 角度往返、过调制钳位、无效母线）、
PI（积分、饱和限幅、退饱和、无扰切换、`Pi_SetGains` 保留积分/收紧限幅）、参数校验、双缓冲（旧 buf 不被改写、非法参数不切换、revision 递增）、
`FocCtrl_Run` 按 revision 重装增益（不 bump 不改增益、重装保留积分）、快照读写、闭环 RL 对象阶跃。

## 编译（Keil）

```
UV4.exe -j0 -r mdk\pmsm_current_loop.uvprojx -o build.log
```

工程分组：`core / user_common / user_config / user_control / user_algo / user_hal / user_bsp / user_service / user_app / device`。

## 下一步

- **P2**：核对 `bsp_pwm` 引脚/死区并上板测波形（先低压限流、不接电机）；实现 `bsp_adc`（按 FPGA 同步/AD7606 或 MCU 注入方案）、`bsp_encoder`；使能 `TIM1_UP_TIM10_IRQn` 并在中断中调 `FocCtrl_Run()` + `HalPwm_SetDuty()` + `SrvSnapshot_Write()`；开环 V/f 验证。
- **P3**：闭环电流环 + 保护（过流/母线/角度/堵转，接 BKIN 硬件刹车）+ 快照上报（VOFA+/上位机）+ 命令入口（`App_Sm_RequestRun`）+ 上电零漂/零位标定。
- **P4**：`algo_calib`（零漂/零位/R-L 辨识）、`algo_adaptive`、`algo_selftest`（阶跃/扫频 + 指标）。

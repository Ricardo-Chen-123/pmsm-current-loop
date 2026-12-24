# user/ — STM32F427 单电机 PMSM 电流环固件（分层架构）

裸机 StdPeriph 工程（AC5 / C99 / 硬浮点 FPU）。按 `app / service / control / algo / hal / bsp / config` 七层组织，
当前为 **P0+P1 阶段**：目录、配置、调度器、状态机、HAL 接口桩、控制数学层与 PC 对拍已完成；
TIM1/ADC/编码器驱动与真实电流环中断在 P2–P4 接入。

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
| `config/config.h/.c` | `CtlParams_t`、`Cfg_LoadDefaults()`（带宽法生成 PI 增益）、`Cfg_Validate()` |
| `control/foc_math.h/.c` | 等幅值 Clarke / Park / 反 Park / 电压圆限幅 / min-max SVPWM / 角度归一化 |
| `control/pi.h/.c` | 位置式 PI：输出限幅 + 反算抗饱和（`kaw`）+ `Pi_Track()` 无扰切换 |
| `control/foc_ctrl.h/.c` | `FocCtrl_Run()`：Clarke→Park→d/q PI→圆限幅→反 Park→SVPWM，输出 duty/快照 |
| `hal/`（`hal_pwm`、`hal_sense`、`hal_angle`、`hal_comm`、`hal_time`、`hal_wdg`） | 薄封装，上层只认 HAL 接口 |
| `bsp/bsp_uart.c/.h` | USART2（PD5/PD6，115200）调试串口，阻塞发送 |
| `bsp/bsp_tick.c/.h` | 1 ms SysTick 时基 `BspTick_GetMs()` |
| `bsp/bsp_can.c/.h` | CAN1（PD0/PD1，1 Mbps）与 C620 回传解析（`motor_angle/rpm/cur[4]`），当前保留备用（GBK 编码） |
| `bsp/bsp_irq.c` | 内核异常处理 |
| `bsp/`（`bsp_pwm`、`bsp_adc`、`bsp_encoder`、`bsp_iwdg`） | **接口桩**：能编译、可调用，不操作硬件；P2/P3 填实现 |
| `service/srv_param.c/.h` | 参数双缓冲：后台改本地副本 → 校验 → 原子切索引，控制中断下周期生效 |
| `service/srv_fault.c/.h` | 故障位锁存，置位立即 `HalPwm_Enable(false)`，需清除后复位 |
| `service/srv_report.c/.h` | 串口文本上报（boot、状态切换） |
| `algo/`（`algo_calib`、`algo_adaptive`、`algo_selftest`） | 自标定/自适应/自验证占位模块（P4） |
| `app/app_sm.c/.h` | 状态机：`INIT→IDLE→CALIB→ALIGN→OPEN_LOOP→CLOSED_LOOP`，故障→`FAULT` |
| `app/app_sched.c/.h` | 协作式周期调度器（只在主循环运行） |
| `app/main.c` | 启动顺序与主循环，不放业务逻辑 |

## 当前状态说明（P0+P1）

- 上电流程：`BOOT OK` → 时钟/串口/PWM/采样/角度/看门狗初始化 → 参数/故障初始化 → 状态机 `INIT` → 1 ms 后 `IDLE`（PWM 关闭）。
- 目前**没有使能命令入口**，实际运行会停在 `IDLE`；`CALIB`（20 ms）、`ALIGN`（200 ms）、`OPEN_LOOP`（100 ms）是占位流程，`CLOSED_LOOP` 尚未接 TIM1 中断，均在 P2/P3 替换。
- `FocCtrl_Run()` 已通过 PC 闭环对拍（RL 对象 5 A iq 阶跃，28 项检查全过），但未在板端调度。
- Keil 已验证 0 Error / 0 Warning，编译使用硬件 FPU 指令（`__hardfp_*` / `VLDR/VMUL`）。

## 单位约定

电流 A、电压 V、占空比 0..1、角度机械角/电角度均 rad（归一化到 `[0, 2π)`）、角速度 rad/s、电感 H、电阻 Ω、磁链 Wb。
SVPWM 线性区相电压幅值 `Vbus/√3`，圆限幅取 `v_util * Vbus / √3`。

## PC 单测

`tests/test_foc_math.c`（不在 Keil 工程内），从工程根目录执行：

```bash
zig cc -std=c99 -Wall -Wextra -O2 -Iuser/config -Iuser/control \
  tests/test_foc_math.c user/config/config.c user/control/foc_math.c \
  user/control/pi.c user/control/foc_ctrl.c -lm -o tests/out/test_foc_math.exe
tests/out/test_foc_math.exe
```

覆盖：Clarke 等幅值/零序抑制、Park/InvPark 互逆、角度归一化、圆限幅、SVPWM（零矢量、线性极限、12 角度往返、过调制钳位、无效母线）、PI（积分、饱和限幅、退饱和、无扰切换）、参数校验、闭环 RL 对象阶跃。

## 编译（Keil）

```
UV4.exe -j0 -r mdk\pmsm_current_loop.uvprojx -o build.log
```

工程分组：`core / user_common / user_config / user_control / user_algo / user_hal / user_bsp / user_service / user_app / device`。

## 下一步

- **P2**：`bsp_pwm`（TIM1 三相互补 + 死区 + 中心对齐 + 更新中断）、`bsp_adc`（按 FPGA 同步/AD7606 或 MCU 注入方案实现）、`bsp_encoder`（M3508 电角度/编码器）；在 TIM1 中断中调 `FocCtrl_Run()` 并接 `HalPwm_SetDuty()`；开环 V/f 验证。
- **P3**：闭环电流环 + 保护（过流/母线/角度/堵转）+ 快照与 VOFA+ 上报 + 命令入口（`App_Sm_RequestRun`）。
- **P4**：`algo_calib`（零漂/零位/R-L 辨识）、`algo_adaptive`、`algo_selftest`（阶跃/扫频 + 指标）。

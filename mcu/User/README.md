# User/ —— 七层业务代码目录（CubeMX 永不触碰）

本目录放在 `Core/` 之外，CubeMX 重新生成代码时不会改写这里的任何文件。
目标芯片为 **A 板（RoboMaster 开发板 A 型）`STM32F427IIH6`（UFBGA176，2MB Flash）**，主晶振 12 MHz。

## 目录职责

| 目录 | 内容 | 依赖规则 |
|---|---|---|
| `app/` | 状态机 `app_sm`、后台调度 `app_sched`、入口 `app_entry` | 只调用 service / hal / config |
| `service/` | 参数双缓冲 `srv_param`、故障管理 `srv_fault`、快照 `srv_snapshot`、上报 `srv_report`、命令解析 `srv_cmd`、遥测 `srv_telem` | 只调用下层，不碰寄存器（`srv_cmd.c` 连 HAL 都不依赖，PC 可直接编译单测） |
| `control/` | FOC 数学层 `foc_math`、PI 抗饱和 `pi`、电流环 `foc_ctrl` | 纯 C 数学，不 include `stm32f4xx.h`（PC 单测直接编译这一层） |
| `algo/` | 自标定 `algo_calib`、自适应 `algo_adaptive`、自验证 `algo_selftest` | 纯算法与状态逻辑 |
| `hal/` | 对上层暴露的统一硬件接口（pwm/adc/angle/comm/time/wdg/crit） | 内部转调 `bsp/`，只向下依赖 |
| `bsp/` | 板级外设实现：时基、串口、PWM、CAN、临界区及 ADC/编码器/看门狗桩 | 包在 CubeMX 外设句柄之上；中断入口统一在 `Core/Src/stm32f4xx_it.c` |
| `config/` | `board_config.h`（板级宏/引脚记录/中断优先级）与 `config.c/.h`、电机/控制参数头 | 纯宏与参数，不依赖 HAL 头 |

未迁入的旧文件及原因：
- `app/main.c` → 启动顺序已原样放进 `app/app_entry.c` 的 `App_Boot()`，主循环体在 `App_LoopStep()`，由 `Core/Src/main.c` 的 `USER CODE` 区调用。
- `bsp/bsp_irq.c` → 内核异常与中断向量统一由 CubeMX 的 `Core/Src/stm32f4xx_it.c` 管理，不能重复定义。
- `common/interrupt.h` 等 → 无任何模块引用，且 `interrupt.h` 的宏保护 `__STM32F4xx_IT_H` 会与 CubeMX 的 `stm32f4xx_it.h` 撞车。

## 在 CubeMX 重新生成代码时的铁律

1. **外设参数在 `.ioc` 改，不在生成的 `tim.c/can.c/usart.c` 里硬改**（`can.c` 的 AutoBusOff/AutoRetransmission、上下拉等已全部同步写回 `.ioc`，重生成不会丢）。
2. 自己的代码只写进 `Core/Src/*.c` 的 **`/* USER CODE BEGIN ... */ ... /* USER CODE END ... */`** 之间，或放进 `User/` 目录。当前 `main.c` 只用了 3 个钩子：
   - `Includes`：`#include "app_entry.h"`
   - `2`（所有 `MX_*_Init()` 之后）：`App_Boot();`
   - `3`（`while(1)` 循环体内）：`App_LoopStep();`
3. **时钟和时基只配一次**：`HAL_Init()` 和 `SystemClock_Config()` 由 `main()` 调用；`bsp_tick.c` 不再重配 PLL、不再定义 `SysTick_Handler`（`it.c` 里已有）。
4. **中断入口只能有一份**：不要在 `User/bsp` 里写 `SysTick_Handler`、`CAN1_RX0_IRQHandler`、内核异常 Handler。CAN 接收解析放在 `HAL_CAN_RxFifo0MsgPendingCallback`（在 `bsp_can.c` 中，`it.c` 的 `HAL_CAN_IRQHandler` 会自动调到它）。
   - **唯一例外 `USART2_IRQHandler`**：`.ioc` 当前**未开** USART2 全局中断（`stm32f4xx_it.c` 里没有这个函数），所以直接定义在 `User/bsp/bsp_uart.c`（优先级宏 `BOARD_IRQ_PRIO_UART = 3U`，低于 PWM=0 / SysTick=1 / CAN=2）。**若日后在 CubeMX 里勾选 USART2 global interrupt 重新生成，`stm32f4xx_it.c` 会出现同名函数导致重定义——届时必须删掉 `bsp_uart.c` 末尾的 `USART2_IRQHandler`。**
5. **不要重复定义 `HAL_*_MspInit`**：`usart.c`、`can.c`、`tim.c` 里已经各有一份。七层 `bsp` 直接 `extern` 使用 CubeMX 句柄 `htim1` / `huart2` / `hcan1`（通过 `#include "tim.h"` 等）。

## 硬件与安全注意（A 板）

- **TIM1 PWM 为单端输出**：PA8(CH1)、PA9(CH2)、**PE13(CH3)**（不是默认 PA10）。A 板电调口未引出 CHxN 下桥；PA7 是板载 OLED、PA10 是 USB_FS_ID，严禁当 PWM 下桥用。
- **上电默认关断**：`BspPwm_Init()` 只置 `CCxE` 并保持 `CEN=0`、`MOE=0`（刻意不调 `HAL_TIM_PWM_Start`，因为它会自动打开 MOE）。只有状态机进入闭环运行调 `HalPwm_Enable(true)` 才会输出波形。
- 电流闭环目前**尚未接 ADC 采样和 TIM1 更新中断**（`bsp_adc` 返回无效 0），状态机默认也不会主动开 PWM（需外部 `App_Sm_RequestRun(true)`）。上板第一步先在 `IDLE` 状态用示波器核对 PA8/PA9/PE13 波形与 UEV 频率（10 kHz / RCR=1 实测确认）。
- **CAN**：CubeMX `MX_CAN1_Init` 只初始化不开通。要收发 C620 前需调用一次 `CAN_INIT()`（在 `User/bsp/bsp_can.c`，幂等，配置全通过过滤器、`HAL_CAN_Start`、开 FIFO0 通知）；发送用 `CAN_Send_4(&hcan1, id, ...)` 或 `CAN_Send_4(CAN1, id, ...)`，回传在 `motor_angle/rpm/cur[4]`。
- **PG13 是激光头**，保持默认输入，不要乱配输出。LED 为 `LED_R=PE11`、`LED_G=PF14`（如要点灯可在 `.ioc` 配这两个脚）。

## USART2 上位机协议与非阻塞串口（`srv_cmd` / `srv_telem`）

- `bsp_uart.c` 使用 TX（2048 B）/ RX（512 B）双 SPSC 环形缓冲 + `TXE`/`RXNE` 中断非阻塞收发：`BspUart_Puts` 入队即返回，不再 `HAL_UART_Transmit` 死等；ISR 内读 `SR`+`DR` 同时清 `RXNE`/`ORE` 等标志。
- `srv_telem.c` 在 `App_LoopStep()` 里轮询：取字节按 `\n` 组行交 `srv_cmd` 处理，并按周期（默认 **5 ms = 200 Hz**，`JustFloat 6 通道 = 28 字节/帧`）发送 `[iq_ref, iq, id, ia, ib, vbus]`。`ia/ib/vbus` 在 ADC 桩未接入时填 **NaN**，不伪造数据。TX 空间不足一整帧时整帧丢弃并计数，不发半帧。
- 命令集：`PING`、`START`/`STOP`、`GET PARAM`、`SET Kp|Ki|Kpd|Kid|Ilim <v>`（走 `SrvParam_Update`/`Cfg_Validate` 双缓冲校验）、`IQREF <A>`（或 `STEP`，按 `i_limit_a` 限幅，不强开 PWM）、`BIN 0|1`（FireWater 文本 / JustFloat 二进制）、`TLM <ms>`（0 关闭）、`FAULT CLR`（先撤运行请求再清故障，防自动重启）、`SWEEP`（回 `ERR SWEEP_NOT_IMPL`）。
- 带宽约束：115200 8N1 ≈ 11.5 KB/s，6ch 二进制 28 B/帧 → 200 Hz（5.6 KB/s）可稳定跑；500 Hz / 1 kHz 需升波特率到 921600（并在上位机同步改波特率）。
- 接线：A 板 J18 `pin4=PD5(TX)`、`pin3=PD6(RX)`、`pin2=GND`（USB-TTL RXD↔PD5 交叉、共地）。

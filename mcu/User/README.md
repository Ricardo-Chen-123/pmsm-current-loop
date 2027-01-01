# User/ —— 六层业务代码目录（CubeMX 永不触碰）

本目录放在 `Core/` 之外，CubeMX 重新生成代码时不会改写这里的任何文件。
当前宿主工程目标芯片为迁移前骨架 **`STM32F427IIH6`**（主晶振 12 MHz）；`control/`、`service/`、`app/` 的逻辑与具体 MCU 无关，P1 目标平台为 **`STM32G474RE`**。

## 目录职责（六层，原 `algo/` 已删除）

| 目录 | 内容 | 依赖规则 |
|---|---|---|
| `app/` | 状态机 `app_sm`、后台调度 `app_sched`、入口 `app_entry` | 只调用 service / hal / config |
| `service/` | 参数双缓冲 `srv_param`、故障管理 `srv_fault`、快照 `srv_snapshot`、上报 `srv_report`、命令解析 `srv_cmd`、遥测 `srv_telem` | 只调用下层，不碰寄存器（`srv_cmd.c` 连 HAL 都不依赖，PC 可直接编译单测） |
| `control/` | FOC 数学层 `foc_math`、PI 抗饱和/预置 `pi`、电流环与 P1 策略/观测器 `foc_ctrl` | 纯 C99 数学，不 include `stm32f4xx.h`（PC 单测直接编译这一层） |
| `hal/` | 对上层暴露的统一硬件接口（pwm/sense/angle/comm/time/wdg/crit） | 内部转调 `bsp/`，只向下依赖 |
| `bsp/` | 板级外设实现：时基、串口、PWM、临界区及 ADC/编码器/看门狗桩（原 `bsp_can.*` 已删除） | 包在 CubeMX 外设句柄之上；中断入口规则见下 |
| `config/` | `board_config.h`（板级宏/引脚记录/中断优先级）与 `config.c/.h`、`motor_config.h` | 纯宏与参数，不依赖 HAL 头 |

## 在 CubeMX 重新生成代码时的铁律

1. **外设参数在 `.ioc` 改，不在生成的 `tim.c/can.c/usart.c` 里硬改**。当前 F427 `.ioc` 仍保留 CAN1 外设初始化 `MX_CAN1_Init`，只是删掉了 C620 应用层 `bsp_can.c`；迁移到 G4 时在 G4 新 `.ioc` 里直接不勾 CAN、改勾 SPI。
2. 自己的代码只写进 `Core/Src/*.c` 的 **`/* USER CODE BEGIN ... */ ... /* USER CODE END ... */`** 之间，或放进 `User/` 目录。当前 `main.c` 只用了 3 个钩子：
   - `Includes`：`#include "app_entry.h"`
   - `2`（所有 `MX_*_Init()` 之后）：`App_Boot();`
   - `3`（`while(1)` 循环体内）：`App_LoopStep();`
3. **时钟和时基只配一次**：`HAL_Init()` 和 `SystemClock_Config()` 由 `main()` 调用；`bsp_tick.c` 不重配 PLL、不重复定义 `SysTick_Handler`。
4. **中断入口只能有一份**：不要在 `User/bsp` 里写 `SysTick_Handler`、`TIM1_UP_TIM10_IRQHandler`（除非同步删掉 `stm32f4xx_it.c` 中的生成版本）或内核异常 Handler。
   - **当前唯一例外 `USART2_IRQHandler`**：F427 `.ioc` 未开 USART2 全局中断（`stm32f4xx_it.c` 里没有该函数），故定义在 `User/bsp/bsp_uart.c`（优先级宏 `BOARD_IRQ_PRIO_UART = 3U`）。**若日后在 CubeMX 勾选 USART2 global interrupt，必须删掉 `bsp_uart.c` 末尾的 `USART2_IRQHandler`，否则链接重定义。**
   - CAN 的 `HAL_CAN_RxFifo0MsgPendingCallback` 现在回到 HAL 默认弱定义（空操作），不再有任何 C620 报文解析。
5. **不要重复定义 `HAL_*_MspInit`**：`usart.c`、`tim.c` 里已各有一份。`bsp` 直接 `extern` 使用 CubeMX 句柄 `htim1` / `huart2`。

## 硬件与安全注意（F427 骨架与 P1 通用纪律）

- **当前 F427 骨架 TIM1 为单端输出**（PA8、PA9、PE13），不能直接驱动三低边功率板的两路互补输入；P1 上功率必须用 G474RE 的 **6 路互补 PWM + 死区**。
- **上电默认关断**：`BspPwm_Init()` 只置 `CCxE` 并保持 `CEN=0`、`MOE=0`（不调 `HAL_TIM_PWM_Start`）。只有状态机显式请求闭环运行才会打开 `MOE`。
- **P1 中断态安全纪律**：
  - 正式基线 `AOE=0`：Break 后 `MOE` 保持为 0，须由软件在确认控制器恢复状态（积分器已冻结或预置）后重写 `MOE`；`AOE=1` 自动恢复仅作低能量对照。
  - `OISx=0, OISxN=1` 使三低边沟道导通 = **ASC 主动短路制动**，只允许低速、低母线电压、限流电源与短窗口；固件层也应限制该模式持续拍数与允许的最大 `ωe`。
  - Hi-Z 下反馈电流正半周保留、负半周削零，三相估计之和不为零，**禁止做 `ic = -(ia+ib)` 重构**，也禁止把 `FocOutput_t` 里的指令 `vd_v/vq_v` 当成中断期电机端实际电压。
- 电流闭环在 F427 骨架上**尚未接 ADC 注入采样和 TIM1 更新中断**（`bsp_adc` 返回无效值，`FocCtrl_Run` 未挂中断），状态机默认不会主动开 PWM。
- 早期 A 板备注（仅 F427 适用）：PG13 为激光头保持输入；LED 为 `PE11`/`PF14`。

## USART2 上位机协议与非阻塞串口（`srv_cmd` / `srv_telem`）

- `bsp_uart.c` 使用 TX（2048 B）/ RX（512 B）双 SPSC 环形缓冲 + `TXE`/`RXNE` 中断非阻塞收发：`BspUart_Puts` 入队即返回；ISR 内读 `SR`+`DR` 清标志。
- `srv_telem.c` 在 `App_LoopStep()` 里轮询：取字节按 `\n` 组行交 `srv_cmd`，并按周期（默认 **5 ms = 200 Hz**，`JustFloat 6 通道 = 28 字节/帧`）发送 `[iq_ref, iq, id, ia, ib, vbus]`。ADC 桩未接入时 `ia/ib/vbus` 填 **NaN**，不伪造数据。TX 空间不足一整帧时整帧丢弃并计数。
- 命令集：`PING`、`START`/`STOP`、`GET PARAM`、`SET Kp|Ki|Kpd|Kid|Ilim <v>`、`IQREF <A>`（或 `STEP`，按 `i_limit_a` 限幅，不强开 PWM）、`BIN 0|1`、`TLM <ms>`、`FAULT CLR`、`SWEEP`（回 `ERR SWEEP_NOT_IMPL`）。
- 带宽约束：115200 8N1 ≈ 11.5 KB/s，6ch 二进制 28 B/帧 → 200 Hz（5.6 KB/s）可稳定跑；更高帧率需升波特率到 921600（上位机同步改）。
- 迁移 G4 后的数据记录补充：正式中断实验不只用 200 Hz 慢遥测看峰值，须用片内 **TIM1/DMA 环形缓冲**记录触发前后窗口的原始 ADC 码、`id/iq` 积分器、`θe` 与中断/恢复标志，再在试验间隙批量上传并附帧序号/CRC。

## 控制器状态机与 P1 接口备注

- `app_sm.c` 中 `APP_STATE_CALIB` 枚举编号保留（兼容旧遥测/上位机状态码），但**在线参数地图标定已删除**：该状态现在只是 `APP_ADC_CHECK_TIME_MS = 50 ms` 的 ADC 零偏自检占位窗口，接 G4 ADC 后实现真实零偏核对。
- 在控制中断（G4 目标 10–20 kHz，当前默认 `CTRL_FREQ_HZ=10000`）中推荐调用顺序：
  1. 读取注入组 ADC 原始码 → 零偏/增益换算 → 根据 `bridge_mode` 与 CSA 标定得到 `ia/ib/ic`（Hi-Z 下负半周通道读数会接近 0，直接传入 Clarke/Park，不做三相和强约束修正）；
  2. 读编码器得 `theta_mech_rad` 与 `omega_e_rad_s`，读母线电压 `vbus_v`，并按当前 `MOE`/`OIS` 填入 `bridge_mode`；
  3. 调 `FocCtrl_Run`（内部完成策略 A/B/C/D 与观测器步进）；
  4. 若 `MOE` 应由软件恢复（策略 D 预置完成后）再写 `MOE=1`；正常态写 `duty[0..2]` 到 CCR 预装载寄存器。

# mcu —— STM32F427IIH6（A 板）电流环工程（CubeMX + HAL 标准工程）

- 主控：**RoboMaster 开发板 A 型，`STM32F427IIH6`（UFBGA176，2 MB Flash）**，HSE = 12 MHz，SYSCLK = 180 MHz。
- 工程形态：**STM32CubeMX 生成的标准 MDK-ARM 工程（AC5，C99，硬浮点 `FPU2`）**，`.ioc` 与代码一一对应，后续加 ADC 注入、TIM1 更新中断、BKIN 直接在 CubeMX 图形界面配置后重新生成。
- 七层架构：`User/app`、`User/service`、`User/control`、`User/algo`、`User/hal`、`User/bsp`、`User/config` 放在 **`User/` 独立目录**（不在 `Core/` 里），CubeMX 重生成永远不会覆盖。
- 底层来源：2026-12-27 由手工拼 HAL 目录改为 **CubeMX 原生工程 + 七层移植**（此前的手工 HAL 版与更早的 SPL 版已废弃，保留在 git 历史中作对照）。
- 验证状态：Keil AC5 全量重建 **0 Error(s), 0 Warning(s)**（接入串口命令/遥测后 `Code=25368 RO-data=1300 RW-data=164 ZI-data=8356`），PC 单测 `test_foc_math` **42 checks, 0 failed** + `test_srv_cmd` **34 checks PASSED**，并与上位机 v0.3.0 做过真实 `srv_cmd.c` DLL 往返联测。**尚未上板实测**（无 A 板/F427 板在手边）。

## 目录说明

```
mcu/
├── pmsm_cubemx.ioc          # CubeMX 工程配置（改外设/中断/引脚先改这里）
├── Core/
│   ├── Inc/  Src/           # main.c、tim.c、can.c、usart.c、gpio.c、stm32f4xx_it.c、hal_msp.c、hal_conf.h
├── Drivers/                 # CubeMX 拷贝的最小必要 HAL + CMSIS 驱动源码
├── User/                    # 七层代码（app/service/control/algo/hal/bsp/config），详见 User/README.md
├── tests/                   # PC 端单测（与目标机解耦的 FOC/PI/参数/快照对拍）
└── MDK-ARM/
    ├── pmsm_cubemx.uvprojx  # Keil 工程（宏 USE_HAL_DRIVER, STM32F427xx）
    ├── pmsm_cubemx.uvoptx   # 已配置 CMSIS-DAP（DAP-Link）调试/烧录，Flash 算法 STM32F4xx_2048.FLM
    ├── startup_stm32f427xx.s# 启动文件（Stack 0x400，Heap 0x1000；已加入 Drivers/CMSIS 分组，FileType=2）
    └── RTE/                 # RTE_Components.h
```

## 编译、烧录与测试

### Keil 编译
直接用 Keil uVision5 打开 `MDK-ARM/pmsm_cubemx.uvprojx`，按 Rebuild。

### 下载（DAP-Link）
工程已预设 `BIN\CMSIS_AGDI.dll`（CMSIS-DAP）与 2 MB Flash 擦写算法。若换机器后提示找不到 DAP：
Keil → Options for Target → Debug 选 `CMSIS-DAP Debugger` → Settings → 确认 Port 为 `SW` 能扫到 `ARM CoreSight SW-DP`，Flash Download 勾选 `Reset and Run`。

### PC 单测（FOC 42 项 + 串口命令 34 项，不依赖 MCU 硬件）
在本目录（`mcu/`）下执行（先建输出目录；zig 若不在 PATH 用绝对路径）：
```sh
mkdir -p tests/out
zig cc -std=c99 -Wall -Wextra -O2 -IUser/config -IUser/control -IUser/service \
  tests/test_foc_math.c User/config/config.c User/control/foc_math.c User/control/pi.c \
  User/control/foc_ctrl.c User/service/srv_param.c User/service/srv_snapshot.c \
  -lm -o tests/out/test_foc_math.exe
tests/out/test_foc_math.exe

# 上位机命令解析器单测（链接真实 srv_cmd.c + srv_param.c + config.c）
zig cc -std=c99 -Wall -Wextra -Werror -IUser/config -IUser/app -IUser/service \
  tests/test_srv_cmd.c User/service/srv_cmd.c User/service/srv_param.c User/config/config.c \
  -o tests/out/test_srv_cmd.exe
tests/out/test_srv_cmd.exe
```
本机 zig 位置：`/c/zig/zig-x86_64-windows-0.16.0/zig.exe`（注意不在默认 PATH 中）。

## 当前外设与 A 板引脚映射（均已按 A 板原理图核对）

| 外设 | 参数 | A 板引脚 | 说明 |
|---|---|---|---|
| SYS / RCC | HSE 晶振 12 MHz，PLL M=12/N=360/P=2，OverDrive 开，Flash Latency 5；SWD 调试开启 | PH0/PH1 晶振，PA13/PA14 SWD | HCLK 180 MHz、APB1 45 MHz、APB2 90 MHz |
| TIM1 | 中心对齐 1，PSC=0，ARR=8999，RCR=1，CCR 预装载开，PWM1，初始 Pulse=4500，BRK 关，OSSR/OSSI 开 | **PA8 (CH1)**、**PA9 (CH2)**、**PE13 (CH3)** | **单端输出（A 板电调口无 CHxN 下桥）**；下拉 Pull-down；上电默认 MOE=0 关断 |
| USART2 | 异步 115200 8N1，非阻塞环形缓冲 + RXNE/TXE 中断（优先级 3），J18 排针 | **PD5 (TX)**、**PD6 (RX)** | AF7，上拉；`srv_cmd` 命令解析 + `srv_telem` 默认 5ms JustFloat 6ch 遥测；`USART2_IRQHandler` 在 `bsp_uart.c`（勿在 `.ioc` 重复开全局中断） |
| CAN1 | 1 Mbps（Prescaler=3，BS1=9TQ，BS2=5TQ，SJW=1），AutoBusOff=Enable，AutoRetransmission=Enable，RX0 中断抢占优先级 2 | **PD0 (RX)**、**PD1 (TX)** | AF9；`CAN_INIT()` 后才 `HAL_CAN_Start` 并开全通过过滤器；回调解析 C620 `0x201~0x204` |

## 关键设计约定（防重生成翻车）

- 七层代码只放 `User/`，`main.c` 只改 `USER CODE BEGIN/END` 块；其余细节与踩坑禁忌全部见 [`User/README.md`](User/README.md)。
- 热路径保持寄存器直写：`BspPwm_SetDuty` 写 `TIM1->CCR1..3` 预装载寄存器，`BspPwm_Enable` 控制 `MOE`/`CEN`；`bsp_crit` 用 CMSIS `PRIMASK`。
- 刻意不调 `HAL_TIM_PWM_Start`（它内部会立即打开 `MOE` 和 `CEN`），保证初始化阶段输出绝对关断。
- 控制中断 `TIM1_UP_TIM10_IRQHandler` 尚未开启（留给 C1/P3 接 `FocCtrl_Run`），ADC/编码器/看门狗仍是桩接口。

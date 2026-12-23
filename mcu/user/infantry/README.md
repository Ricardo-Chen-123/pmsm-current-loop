# STM32F427 裸 SPL 工程（底盘工程清底库版）

来源：`Desktop\RV培训\template`（RM 社团训练工程模板）的一份拷贝，**已删除 RM 底库（各 Driver_* / library/*），只保留 ST 官方 StdPeriph 库 + 自写的底盘代码**。
编译结果与原始工程一致：0 Error(s), 0 Warning(s)（AC5 / V5.06u6，Code≈7.1 KB）。

## 目录结构

```
core/                  startup_stm32f427xx.s + CMSIS core 头
device/                ST 官方 StdPeriph 驱动（inc/src，43 个外设）
user/common/           stm32f4xx.h / stm32f4xx_conf.h / system_stm32f4xx.c / macro.h / interrupt.h
user/infantry/         自写应用层（main / DBUS / Chassis / PID / Motor / CAN / Tick / uart / GPIO / interrupt）
mdk/infantry.uvprojx   Keil 工程（已去掉底库分组）
```

## 相对原工程改了什么

| 项 | 处理 |
|---|---|
| `library/`（atom / freertos / mpu6500 / ist8310 / bmi088 / oled / vegmath） | 删除 |
| `driver/`（Driver_BSP / CAN / DBUS / PID / Motor / Chassis / Gyroscope / Bridge / Protocol …） | 删除 |
| `user/infantry/tasks.c/.h`、`handle.h`、`config.h`、`protocol.h` | 删除（FreeRTOS 任务与底库全局对象，本工程已不用） |
| `main.c` | 去掉 8 行底库 include（config/handle/FreeRTOS/task/tasks）与 `#define __HANDLE_GLOBALS` |
| `Chassis.c` | 去掉 `#include "vegmath.h"`（未用到） |
| `interrupt.c` | 删掉依赖底库的 EXTI2 / EXTI9_5 / USART3 / USART6 / UART7 / UART8 / CAN2_RX0 / TIM2，只留 NMI / HardFault / MemManage / BusFault / UsageFault / DebugMon |
| `infantry.uvprojx` | 去掉 library、driver 两个分组与 tasks.c；宏改为 `STM32F427_437xx,USE_STDPERIPH_DRIVER`；包含路径改为 `..\core;..\user\common;..\user\infantry;..\device\inc` |

保留下来的中断入口：`USART1_IRQHandler`（DBUS.c）、`CAN1_RX0_IRQHandler`（CAN.c）、`SysTick_Handler`（Tick.c）。

## 时钟与芯片事实（从原工程带过来）

- 芯片：STM32F427II，IROM `0x08000000` 2 MB，IRAM `0x20000000` 192 KB + CCM 64 KB
- 外部晶振：**12 MHz**（`HSE_VALUE = 12000000`，与 uvprojx 的 `CLOCK(12000000)` 一致）
- 编译链：ARMCC V5.06u6（AC5），C99

## 编译

用 Keil 打开 `mdk/infantry.uvprojx` 直接 Build，或命令行：

```
UV4.exe -j0 -b mdk\infantry.uvprojx -o build.log
```

（原工程的中断/引脚约定见工作区 `stm32-mecanum-chassis-control/README.md`。）

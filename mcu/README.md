# mcu/ — STM32F427 裸机 SPL 工程（电流环载体）

派生自本人自写的麦轮底盘工程（[stm32-chassis-control](https://github.com/Ricardo-Chen-123/stm32-chassis-control)），**已把 RoboVigor 战队的底库全部剥掉**，只保留 ST 官方 StdPeriph 库和自写应用代码；现在是独立可编译的空工程骨架，用于后续加入三相 PWM / ADC / 电流环。

- 芯片：STM32F427II，IROM 2 MB @0x08000000，IRAM 192 KB + CCM 64 KB
- 外部晶振 12 MHz（`HSE_VALUE = 12000000`）
- 工具链：Keil MDK + ARMCC V5.06u6（AC5），C99
- 构建：`UV4.exe -j0 -b mdk\infantry.uvprojx -o build.log` → **0 Error(s), 0 Warning(s)**（Code 7080 B）

## 目录

```
core/           startup_stm32f427xx.s + CMSIS core 头
device/         ST 官方 StdPeriph 驱动（43 个外设 inc/src）
user/common/    stm32f4xx.h / stm32f4xx_conf.h / system_stm32f4xx.c / macro.h
user/infantry/  应用层：main / DBUS / Chassis / PID / Motor / CAN / Tick / uart / GPIO / interrupt
mdk/            Keil 工程（已去掉底库分组）
```

## 相对原工程删了什么

| 删除项 | 说明 |
|---|---|
| `library/`（freertos / atom / mpu6500 / ist8310 / bmi088 / oled / vegmath） | 底库，未使用 |
| `driver/`（Driver_BSP / CAN / DBUS / PID / Motor / Chassis / Gyroscope / Bridge / Protocol …） | 底库 |
| `tasks.c/.h`、`handle.h`、`config.h`、`protocol.h` | FreeRTOS 任务与底库全局对象 |
| `main.c` 中 8 行底库 include、`Chassis.c` 的 `vegmath.h`、`interrupt.c` 的底库 handler | 去掉后编译干净 |

保留的中断入口：`USART1_IRQHandler`（DBUS.c）、`CAN1_RX0_IRQHandler`（CAN.c）、`SysTick_Handler`（Tick.c）。
底库的引脚/协议说明见 `user/infantry/README.md` 与底盘仓库 README。

## 待做（模块 3）

- [ ] TIM1 三相互补 PWM + 死区（中心对齐、谷底触发 ADC）
- [ ] ADC 注入组：相电流采样（+ 母线电压）
- [ ] 电流环 ISR：Clarke/Park → PI → 反 Park → SVPWM，写回 TIM1 CCR
- [ ] 参数标定与在线增益写入接口（供后续模块 1/2/4 调用）
- [ ] 串口/上位机遥测（沿用现有 USART2 + VOFA 风格）

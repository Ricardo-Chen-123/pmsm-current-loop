# mcu/ — STM32F427 单电机 PMSM 电流环裸机工程（ST StdPeriph）

从本人自写的麦轮底盘工程（[stm32-chassis-control](https://github.com/Ricardo-Chen-123/stm32-chassis-control)）派生：**已删掉 RoboVigor 战队底库和底盘应用层（遥控器 DBUS、麦轮逆解、四路速度环、调试 GPIO）**，只留 ST 官方 StdPeriph 库 + 单电机电流环需要的底座（串口调试、1 ms 时基、PID 骨架，以及保留备用的 CAN 驱动）。现在是独立可编译的空骨架，电流环本体待写。

- 芯片：STM32F427II，IROM 2 MB @0x08000000，IRAM 192 KB + CCM 64 KB
- 外部晶振 12 MHz（`HSE_VALUE = 12000000`）
- 工具链：Keil MDK + ARMCC V5.06u6（AC5），C99
- 构建：`UV4.exe -j0 -b mdk\pmsm_current_loop.uvprojx -o build.log` → **0 Error(s), 0 Warning(s)**（Code 2576 B）

## 目录

```
core/           startup_stm32f427xx.s + CMSIS core 头
device/         ST 官方 StdPeriph 驱动（43 个外设 inc/src）
user/common/    stm32f4xx.h / stm32f4xx_conf.h / system_stm32f4xx.c / macro.h / interrupt.h
user/current_loop/  单电机电流环底座：main / uart / Tick / PID / CAN / interrupt（+ README）
mdk/            Keil 工程（已去掉底库分组与底盘文件）
```

## 已删除

| 删除项 | 说明 |
|---|---|
| `library/`、`driver/`（freertos / atom / mpu6500 / ist8310 / bmi088 / oled / vegmath、Driver_*） | 战队底库，未使用 |
| `DBUS.c/.h` | 遥控器 DBUS 接收（底盘用） |
| `Chassis.c/.h` | 麦轮逆解（底盘用） |
| `Motor.c/.h` | 4 路速度环 PI + CAN 0x200 发送（底盘用） |
| `GPIO.c/.h` | 按键 EXTI / 指示灯（底盘调试用） |
| `tasks.c/.h`、`handle.h`、`config.h`、`protocol.h` | FreeRTOS 任务与底库全局对象 |

保留的中断入口：`USART2` 调试（uart.c，轮询发送）、`SysTick_Handler`（Tick.c）、内核异常（interrupt.c）、`CAN1_RX0_IRQHandler`（CAN.c，保留）。
原 `USART1_IRQHandler`（DBUS）随模块删除。

## 保留项：CAN（备用）

`CAN.c/.h` 未删：CAN1（PD0/PD1，1 Mbps，`CAN_ABOM=ENABLE` 自动离线恢复）、全 8 字节发送 `CAN_Send_4(CANx, id, c0..c3)`、0x201~0x204 回传中断（`motor_angle[4]` 0~8191 机械角 / `motor_rpm[4]` / `motor_cur[4]`）。
`main.c` 目前未调用 `CAN_INIT()`，只参与编译；后续 C620 黑盒对照、或通过 CAN 下发参数/上报自验证结果时再启用。

## 待做（模块 3）

- [ ] TIM1 三相互补 PWM + 死区（中心对齐、谷底触发 ADC）
- [ ] ADC 注入组：相电流采样（+ 母线电压）
- [ ] 电角度：磁编码器（SPI/ABZ）→ 电角度；先开环验证 PWM/ADC
- [ ] 电流环 ISR：Clarke/Park → PI（d/q）→ 反 Park → SVPWM，写回 TIM1 CCR + 抗饱和
- [ ] 参数标定与在线增益写入接口（供后续模块 1/2/4 调用）
- [ ] 串口/上位机遥测（沿用 USART2 + VOFA 风格），配合 `simulation/` 的 DFT 自验证

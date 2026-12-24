# mcu/ — STM32F427 单电机 PMSM 电流环裸机工程（ST StdPeriph）

从自写的麦轮底盘工程派生，**已删掉底盘应用层**（遥控器 DBUS、麦轮逆解、四路速度环、调试 GPIO），
保留单电机电流环要用的最小底座：ST 官方 StdPeriph 库 + 串口调试 + 1 ms 时基 + PID 骨架 + CAN（备用）。
当前是可编译的空骨架（编译 0 Error / 0 Warning），电流环本体待写。

## 现有内容

| 文件 | 作用 |
|---|---|
| `user/current_loop/main.c` | 上电初始化 USART2 + SysTick，主循环留空（等电流环中断/任务） |
| `uart.c/.h` | USART2（PD5/PD6，115200）VOFA+ 调试输出 |
| `Tick.c/.h` | 1 ms SysTick 时基 `sys_ms`、`Tick_ms()` |
| `PID.c/.h` | 增量式 PI(D) 骨架（速度环时期写法，电流环可能改成位置式 PI） |
| `interrupt.c` | NMI / HardFault / MemManage / BusFault / UsageFault / DebugMon |
| `CAN.c/.h` | 保留：CAN1（PD0/PD1，1 Mbps）初始化、4 路 8 字节发送 `CAN_Send_4()`、0x201~0x204 回传中断（`motor_angle[4]` 机械角 0~8191、`motor_rpm[4]`、`motor_cur[4]`，含 `CAN1_RX0_IRQHandler`）；暂未调用，作 C620 对照/上电调参备用 |
| `mdk/pmsm_current_loop.uvprojx` | Keil 工程（AC5 V5.06u6，宏 `STM32F427_437xx,USE_STDPERIPH_DRIVER`） |

## 已删除的底盘代码

`DBUS.c/.h`（遥控器）、`Chassis.c/.h`（麦轮逆解）、`Motor.c/.h`（4 路速度环 + CAN 0x200）、
`GPIO.c/.h`（按键 EXTI / LED）。
另：RM 社团底库（`library/`、`driver/`、FreeRTOS、`handle.h`/`config.h`/`tasks.c` 等）本来就不在本工程。
`CAN.c/.h` 保留未删（备用，后续 C620 黑盒对照或通过 CAN 下发参数时可直接用）。
原版本见桌面 `RV培训/template` 或 GitHub `Ricardo-Chen-123/stm32-chassis-control`。

## 下一步（电流环）

1. TIM1 三相互补 PWM + 死区，中心对齐，更新中断（目标 10 kHz）
2. ADC 注入/规则组同步采样：相电流 ia、ib（及母线电压）
3. 电角度来源：磁编码器（SPI/ABZ）→ 电角度；先开环 V/f 或电流开环验证 PWM/ADC
4. 电流环：Clarke/Park → PI（d/q 轴）→ 反 Park → SVPWM；限幅 + 抗饱和（增量式输出钳位）
5. VOFA+ 上看 iq 阶跃 / d 轴正弦扫频（配合仿真脚本做自验证）

## 硬件与时钟（源自原工程核实）

- 芯片 STM32F427II，IROM 2 MB @ `0x08000000`，IRAM 192 KB + CCM 64 KB
- HSE = **12 MHz**（`HSE_VALUE = 12000000`），AC5 V5.06u6，C99
- 调试串口 USART2：TX = PD5，RX = PD6（A 板 J18 预留串口）

## 编译

Keil 打开 `mdk/pmsm_current_loop.uvprojx` 直接 Build；或命令行：

```
UV4.exe -j0 -b mdk\pmsm_current_loop.uvprojx -o build.log
```

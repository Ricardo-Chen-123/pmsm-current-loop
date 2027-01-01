# mcu —— STM32 电流环工程（P1 算法已落地；`.ioc` 为 F427 迁移前骨架）

> **阅读前提**：本目录当前 CubeMX 工程 `pmsm_cubemx.ioc` 仍是 **RoboMaster A 板 `STM32F427IIH6`** 的外设配置，作为**迁移前软件载体与 PC 验证宿主**保留，**从未上板跑过电流闭环**。P1 目标硬件是 **Nucleo-G474RE（STM32G474RE）+ DRV8323S/RS SPI 三低边功率板**；G4 新 `.ioc` 将在板子到货前用 CubeMX 新建（见 §5 迁移清单），不在 F427 `.ioc` 上硬改引脚冒充 G4。

- 当前工程形态：STM32CubeMX 生成的 MDK-ARM 工程（**Keil AC5 V5.06u6，C99，硬浮点 `FPU2`**），用户代码全部放在 `User/` 独立目录，CubeMX 重生成不覆盖。
- 六层架构：`User/app`、`User/service`、`User/control`、`User/hal`、`User/bsp`、`User/config`（原 `User/algo` 与 `User/bsp/bsp_can.*` 已删除）。
- 已通过的验证（2027-01-01 复核）：
  - Keil AC5 全量 Rebuild：**`0 Error(s), 0 Warning(s)`**，`Program Size: Code=25032 RO-data=1300 RW-data=112 ZI-data=8408`。
  - PC 单测（`-Wall -Wextra -Werror`）：`test_foc_math` **55 checks, 0 failed** + `test_srv_cmd` **34 checks PASSED**。
  - 与 Python 参考模型对拍：`simulation/scripts/crosscheck_c_model.py` 编译真实 C 源码为 DLL，**12,000 tick 最大绝对误差 `2.342e-05`**。

---

## 1. 目录结构

```
mcu/
├── pmsm_cubemx.ioc          # CubeMX 工程配置（当前为 F427IIH6 骨架；迁移 G4 时新建 G4 .ioc）
├── Core/
│   ├── Inc/  Src/           # main.c、tim.c、can.c、usart.c、gpio.c、stm32f4xx_it.c、hal_msp.c
├── Drivers/                 # CubeMX 拷贝的 STM32F4 HAL + CMSIS 驱动源码
├── User/                    # 六层代码（app/service/control/hal/bsp/config），详见 User/README.md
├── tests/                   # PC 端单测（test_foc_math.c、test_srv_cmd.c；与 MCU 外设解耦）
└── MDK-ARM/
    ├── pmsm_cubemx.uvprojx  # Keil 工程（宏 USE_HAL_DRIVER, STM32F427xx）
    ├── startup_stm32f427xx.s
    └── RTE/                 # RTE_Components.h
```

## 2. 编译、烧录与测试

### Keil 编译
直接用 Keil µVision5 打开 `MDK-ARM/pmsm_cubemx.uvprojx` 按 Rebuild。命令行（Windows）可用：
`UV4.exe -r pmsm_cubemx.uvprojx -j0 -o build.log`（返回码 `0` 为无错）。

### 下载（仅针对当前 F427 骨架）
工程预设 `CMSIS-DAP`（DAP-Link）与 `STM32F4xx_2048.FLM`。G4 到货后换用 Nucleo 板载 ST-LINK，并在新 `.uvprojx` 中切换器件与 Flash 算法。

### PC 单测（不依赖 MCU 硬件）
在本目录（`mcu/`）下执行：

```sh
mkdir -p tests/out

# 控制/PI/参数/快照单测（含 P1 策略 A/B/C/D、圆限幅回代、观测器与上界共 55 项）
zig cc -std=c99 -Wall -Wextra -Werror -O2 -IUser/config -IUser/control -IUser/service \
  tests/test_foc_math.c User/config/config.c User/control/foc_math.c User/control/pi.c \
  User/control/foc_ctrl.c User/service/srv_param.c User/service/srv_snapshot.c \
  -lm -o tests/out/test_foc_math.exe
./tests/out/test_foc_math.exe

# 上位机命令解析器单测（34 项）
zig cc -std=c99 -Wall -Wextra -Werror -IUser/config -IUser/app -IUser/service \
  tests/test_srv_cmd.c User/service/srv_cmd.c User/service/srv_param.c User/config/config.c \
  -o tests/out/test_srv_cmd.exe
./tests/out/test_srv_cmd.exe
```
本机 zig 不在默认 PATH 时路径为 `C:\zig\zig-x86_64-windows-0.16.0\zig.exe`（Git Bash 下 `/c/zig/zig-x86_64-windows-0.16.0/zig.exe`）。编译出的可执行文件与 `tests/out/` 不入库。

## 3. 当前 F427 骨架外设与引脚（迁移 G4 前的事实记录）

| 外设 | 参数 | F427 引脚 | 状态与说明 |
|---|---|---|---|
| SYS / RCC | HSE 12 MHz，HCLK 180 MHz，SWD 开启 | PH0/PH1，PA13/PA14 | CubeMX 标准生成 |
| TIM1 | 中心对齐 1，PSC=0，ARR=8999，RCR=1，PWM1，**单端输出**，**BRK 关** | **PA8 (CH1)**、**PA9 (CH2)**、**PE13 (CH3)** | A 板电调口无 CHxN 下桥；PA7=板载 OLED、PA10=USB_FS_ID 禁作 PWM。热路径 `BspPwm_SetDuty` 直写 `CCR1..3` 预装载寄存器；刻意不调 `HAL_TIM_PWM_Start`（它会立即开 MOE），上电默认 `MOE=0` |
| USART2 | 115200 8N1，非阻塞环形缓冲 + RXNE/TXE 中断（优先级 3） | **PD5 (TX)**、**PD6 (RX)** | `USART2_IRQHandler` 唯一定义在 `User/bsp/bsp_uart.c`（`.ioc` 未勾全局中断，切勿重复开） |
| CAN1 | 1 Mbps，RX0 中断优先级 2 | PD0、PD1 | **C620 驱动 `bsp_can.c` 已删**；CubeMX 生成的 `MX_CAN1_Init` 与 `Core/Src/can.c` 仍在，CAN 收发回调回到 HAL 弱定义。G4 新 `.ioc` 中**移除 CAN1**、改配驱动器 SPI |

**控制中断与 ADC 现状**：`TIM1_UP_TIM10_IRQHandler` 尚未开启，`FocCtrl_Run` 尚未挂进 PWM 更新中断；`bsp_adc`/`bsp_encoder` 仍为桩接口（遥测中 `ia/ib/vbus` 填 NaN）。因此**当前工程只能证明代码逻辑正确与编译通过，不能证明任何硬件闭环指标**。

## 4. P1 控制层接口（`User/control/`）

- `FocCtrl_Init` / `FocCtrl_Reset`：初始化/清积分器与暂态（保留参数与策略选择）。
- `FocCtrl_SetRecovery(c, FOC_REC_A_CONTINUOUS|B_FREEZE|C_REF_RAMP|D_BUMPLESS, ramp_rate_a_per_s, obs_use_for_recovery)`：设置恢复策略；`obs_use_for_recovery=0`（默认）时观测器只监测，不接管闭环或恢复预置的反馈。
- `FocCtrl_Run(c, cfg, in, out)`：执行一拍。调用方须填入 `in->bridge_mode`（`FOC_BRIDGE_NORMAL` / `FOC_BRIDGE_HIZ` / `FOC_BRIDGE_LS_ON`）和 `in->omega_e_rad_s`（编码器电角速度）。中断态的 `bridge_mode` 必须反映**真实桥态**（如 BKIN 后看 `OIS` 配置区分 Hi-Z 与低边导通），不能写死命令态。
- 单次精确抗饱和顺序固定为：`Pi_CalcUnsat` → `Foc_LimitVoltageCircle` 圆限幅投影 → `Pi_ApplyUpdate(u_unsat, u_applied)`，禁止回到旧版「单轴先夹积分器再外补圆限幅差值」的两段式。
- `srv_cmd` 当前串口命令：`PING`、`START`/`STOP`、`GET PARAM`、`SET Kp|Ki|Kpd|Kid|Ilim <v>`、`IQREF <A>`（或 `STEP`）、`BIN 0|1`、`TLM <ms>`、`FAULT CLR`、`SWEEP`（回 `ERR SWEEP_NOT_IMPL`）。策略切换与 `bridge_mode` 注入可在 G4 联调时以最小增量加进 `srv_cmd` 或快照自动状态字。

## 5. 迁移到 Nucleo-G474RE 的必做清单（板到后执行）

1. 新建 STM32G474RE `.ioc`（170 MHz，HSE 按 Nucleo 板载时钟方案配），不沿用 F427 `Core/` 直接换编译目标。
2. TIM1：配 **6 路互补输出**（CH1/1N、CH2/2N、CH3/3N，核对 G474RE Nucleo 排针，避开 PA2/PA3 VCP），中心对齐 PWM；配 `BKIN`（默认低有效，核对滤波位）、正式基线 **`AOE=0`**、`OSSI/OSSR` 与两组 OIS 配置（主矩阵 `OISx=OISxN=0` → Hi-Z；扩展组 `OISxN=1` → 三低边 ASC）。
3. 功率板接口：6x PWM 模式需在 DRV8323 SPI 中配置；配 **SPI 外设**（读写 DRV8323 寄存器：`PWM_MODE`、`CSA_GAIN`、`VREF_DIV`、`CBC`、`TRETRY`、`OCP_MODE`、`COAST`），移除 CAN1。
4. 模拟采样：`SOA/SOB/SOC` 接到可被 **TIM1 触发** 的 ADC 注入通道（查 RM0440 `EXTSEL` 表并用 CubeMX 核对），用中心对齐下溢/指定相位触发，DMA 或注入完成中断搬运原始 ADC 码；核算 `T_valid,x` 窗口与 `CSA_GAIN` 对应的 `t_SET`（5/10/20/40 V/V 典型 150/300/600/1200 ns）。
5. `BKIN` 与 `bridge_mode` 同步：在更新中断里读 `TIM1->BDTR` 的 `MOE` 位与实际驱动器状态决定 `in.bridge_mode`；默认 `AOE=0` 时恢复须软件确认状态后重写 `MOE`。
6. 上电顺序纪律：先在**不接功率级/不接电机**条件下用示波器/DL16 核对 6 路波形、`BKIN` 关断延迟与 `OIS` 静态真值表，再核 ADC 零偏与小信号极性防 PI 正反馈，最后才闭环。

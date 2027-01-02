# PMSM Current Loop · PWM 中断期间的电流测量有效性与 FOC 无扰恢复

**中文题目**：《三相 PMSM 驱动系统 PWM 中断期间的电流测量有效性与 FOC 无扰恢复研究》
**英文题目**：*Current Measurement Validity and Bumpless FOC Recovery Following PWM Interruption in a Three-Shunt PMSM Drive*

本科毕业设计（LJMU 6568，2028 秋–2029 春正式执行）代码与预研仓库。
目标实验平台：**Nucleo-G474RE（STM32G474RE）+ TI DRV8323S/RS（SPI 版）三低边分流功率板 + 24 V 级小功率 PMSM**。

> **当前真实状态（截至 2027-01-01）**
> - **已落盘并通过 PC 验证**：P1 恢复策略 A/B/C/D（含圆限幅预置与单次精确抗饱和回代）、拓扑感知开环电流观测器、半波削零与续流物理参考仿真、C/Python 逐拍对拍。
> - **代码验证**：PC 单测 `test_foc_math` **55 checks, 0 failed**（`-Wall -Wextra -Werror`）+ `test_srv_cmd` **34 checks PASSED**；Keil AC5 全量重建 **0 Error(s), 0 Warning(s)**；C(float32) 与 Python(float64) **8 组配置 × 1500 拍 = 12,000 tick** 对拍最大绝对误差 **`2.342e-05`**。
> - **尚未上板实测**：现有 `mcu/` 的 `.ioc` 仍是迁移前的 STM32F427IIH6（A 板）工程骨架，从未上板跑过闭环；G474RE 新 `.ioc`（6 路互补 PWM、`BKIN`、注入组 ADC 同步触发）尚未建立；P1 功率板与电机**尚未采购**（计划 2027 年 4 月中下旬下单寄学校）。
> - **研究数据纪律**：`simulation/` 当前数值全部是**模型预研结果（preliminary simulation）**，不是台架实测结果；正式论文数据须在 6568 正式期于 G4 台架重采。

---

## 1. 动机与工程痛点：为什么 PWM 中断值得单独研究

> **选题第一原则：从工业痛点出发，贴合工业现状。** 不从算法名词倒推需求，而是用器件手册、芯片应用笔记、车规顶刊与工业标准修订记录交叉验证：这个问题在真实驱动器里存在、工业界正在为它付出成本，且现有成熟方法没有覆盖它。

### 1.1 三低边 FOC 的“便宜”，建立在一个平时看不见的假设上
三低边分流采样是低成本驱动器的主流方案：只用 3 只几毫欧的分流电阻加驱动器内置电流放大器（CSA），省掉隔离式电流传感器。这不是假想限制——TI 官方应用笔记 [SLYT762](https://www.ti.com/lit/an/slyt762/slyt762.pdf) 明确定位其主战场是**约 5 kW 以下紧凑型变频器与 12–60 VDC 低压电机驱动**（家电压缩机、电动工具、低压风机泵等），原因正是近零共模电压、可用非隔离运放，省掉三路相线霍尔/磁通门传感器及其隔离供电的成本与体积。

但代价写在同一批官方文档里：
- **断续测量**：SLYT762 原文 *"Can be measured only when low-side switch is on"*——低边电阻直接测到的不是“相线电流”，而是**低边 MOSFET 源极到功率地之间的支路电流**，且测不到对地短路。它能代表相电流，必须同时满足两个条件：
  1. **续流回路条件**：电流正在流经低边支路（而不是走高边绕组、绕过低边分流电阻，或走上管体二极管回馈母线）；
  2. **采样窗口条件**：ADC 触发时刻落在低边沟道导通的有效窗口内（`T_valid = T_L,on − T_dead − T_blank − t_CSA,set − margin ≥ t_ADC,req`）。TI [ZHCA665](https://ti.com.cn/cn/lit/pdf/zhca665) 定量说明了占空比缩小如何压缩运放建立窗口、导致未稳定采样失真，工业界甚至专门用占空比补偿与 PWM 相移补偿（[SPRACT7](https://www.ti.com/lit/an/spract7/spract7.pdf)、[TIDA-010023](https://www.ti.com/lit/pdf/tiduef6)）来“硬凑”窗口。

正常 SVPWM 由固件保证这两个条件，而上述补偿算法也都默认**开关序列仍由 SVPWM 发生器掌控**。**痛点在于：相电流是绕组电感的状态量，PWM 一关它不会瞬间消失；但采样映射是电路拓扑量，桥臂状态一旦被外部强制改写，分流电阻上的电流路径立刻改变。** 从这一刻起，“绕组里的真实电流”和“MCU 算出来的电流”开始分叉——而控制器不知道。

**那为什么不干脆换相线霍尔传感器绕开这一切？** 对成本不敏感、直接配三路隔离相电流传感器的场合，本文的拓扑映射失真确实大幅缓解；但三低边方案在 5 kW 以下与 12–60 V 低压驱动中凭成本与体积优势长期大规模装机。**只要三低边继续装机，它在异常桥态下的采样盲区就不会消失。** 本课题定位明确限定在固定三低边拓扑。

### 1.2 中断从哪来：不是实验室硬造的故障，而是驱动固件绕不开的状态
| 真实驱动中的中断来源 | 功率桥进入的状态 | 本仓库如何研究与边界 |
|---|---|---|
| **硬件保护触发 `BKIN`**（驱动器故障比较器/`nFAULT` 链路、过压/过流保护动作把 Break 拉低） | 由定时器 `OISx/OISxN`、`OSSI/OSSR`、`AOE` 共同决定：默认 `OIS=0` 落六管 Hi-Z，也可配成三低边导通 | 用受控拓扑（COAST 或固定 `OIS` 配置的 `BKIN`）复现其**中断期间的电气拓扑终态**；**不声称等价于真实 `SEN_OCP` 的亚微秒保护瞬态与阈值行为** |
| **软件主动 COAST / 停机指令**（通信超时、状态机异常退出、上下电切换） | 驱动器关六管进 Hi-Z | 主矩阵直接注入，关断时刻与持续时间精确可控 |
| **短时暂停后的恢复 / 故障清除后重试**（关断窗口很短、功率级和绕组都没坏、桥马上重新使能） | 关断期结束 → 恢复 SVPWM 输出 | **这正是本课题聚焦的恢复段**（`T_off` 为几百 µs 到几 ms 量级） |

很多文献把保护研究聚焦在“怎样在几 µs 内安全关掉管子”（保住 MOSFET 不炸），把容错控制聚焦在“某相桥臂永久损坏后怎样重构电路继续运行”。**但夹在中间这段“桥没坏、只断了一小段时间又恢复使能”的窗口，往往被固件流程简单带过**：保护一清、PWM 一开、PI 接着跑。更何况工业驱动芯片本身就内置了非锁存重试选项（如 DRV832x 系列可配置的自动重试保护模式），说明“关断后要不要重试、怎样安全重投”是芯片与整机厂真实面对的设计状态。本课题研究的就是这段灰色窗口里发生了什么。

### 1.3 恢复冲击的两个物理来源：为什么“接着跑”和“冻结积分器”都不够疼、也不够好
- **来源一：测量映射失真污染控制器状态（积分器 windup）**。六管 Hi-Z 下，正相电流还能经下管体二极管+低边电阻流通，负相电流改走上管体二极管向母线回馈、**绕开低边分流电阻**，于是采样映射变成半波削零 `i_hat_x ≈ max(i_x, 0)`，三相读数之和不再为 0（严禁 `i_c = −(i_a+i_b)` 重构），整电周期平均电流矢量只剩真值的一半。中断期 PI 若继续拿这个假反馈积分，积分器被单向“喂假账”，恢复瞬间吐出过大的电压指令 → 恢复电流大幅超调。
- **来源二：即便冻结积分器（策略 B），恢复第一拍仍有比例电压突跳**。中断期真实电流已被续流和反电势推离给定值 `iq*`，恢复沿误差 `e+` 不为零，`u = Kp·e+ + I_hold` 直接打出比例阶跃。这等于靠一股电流冲击把电机“拽”回目标——落到实机上就是**转矩突跳（NVH / 抖动）和二次触发过流保护的风险**。朴素对策“给参考加斜坡慢慢爬”（策略 C）确实能消冲击，但代价是恢复时间成倍拉长、且性能高度依赖人工调斜坡速率。
- **本课题的核心直觉**：恢复冲击既然主要来自“恢复沿电压指令不连续 + 中断期积分器状态被污染”，那就不要靠模糊试凑——**在恢复那一拍根据桥的实际电压能力与当前误差，解析反推出积分器应有的值 `I_pre = v_target − Kp·e+`（并做电压圆限幅投影）**，让 PI 恢复前后的电压指令自然衔接（策略 D，Bumpless Transfer）。

### 1.4 那为什么不“测不准就换观测器估算”？——先量化测量有效性，再决定信谁
工程上另一个直觉是“采样坏了就用电流观测器顶上”。但开环观测器依赖电机参数（`Rs`、`Ls`）和近似的桥节点电压积分，误差会随时间漂移。**预研模型里出现了一个值得注意的反直觉现象：2 ms 短中断下，低边 ADC 被半波削波后的 `iq` RMS 误差约 0.299 A，反而小于同窗口开环拓扑观测器的 0.651 A（模型口径，见 §5）。**
这提醒我们：**“采样失真”不等于“一定比模型估算差”**。所以本仓库把观测器默认设为只监测、不接管闭环反馈，先用分段物理模型 + GUM 测量不确定度预算把“什么时候测量还有效、误差有多大”讲清楚，再讨论恢复该信谁。

### 1.5 产业现状锚点：与车规安全态回切、晶圆厂暂降恢复同源的问题
三低边的低成本定位与窗口约束已见 §1.1；下面两条产业证据链进一步证明「安全态恢复瞬态冲击」与「切入相位敏感」不是自造痛点，原文均可直接核查（文献 DOI 经 Crossref 核验）：

1. **车规电驱：从 ASC / 安全关断态切回正常控制的瞬态冲击，至今仍在发顶刊解决**
   - Chen et al., *An Effective Nontransient Active Short-Circuit Method for PMSM in Electric Vehicles*, **IEEE Trans. Ind. Electron.**, 70(4): 3571–3580, 2023（DOI: [`10.1109/TIE.2022.3176315`](https://doi.org/10.1109/TIE.2022.3176315)）：摘要明确指出直接切入与退出 ASC 会产生**过大瞬态电流与过冲电压，可能导致永磁体退磁与电机控制器失效**，并以两相短路过渡步在 15 kW 台架上抑制冲击。**这直接证明“从保护/安全态退回正常控制的恢复瞬态”不是纸面伪需求。**
   - Olson et al., *Active Short-Circuit Strategy for PMSMs Enabling Bounded Transient Torque and Demagnetization Current*, **IEEE Access**, vol. 12, pp. 109001–109011, 2024（DOI: [`10.1109/ACCESS.2024.3440015`](https://doi.org/10.1109/ACCESS.2024.3440015)）：为安全态切入显式绘制 **SOA（Safe Operating Area，安全运行域）**，以退磁电流与最大允许转矩冲击划边界；并指出六管全关断（Shutdown/COAST）在转速超过临界值时进入 **UCG（不可控发电）**——反电势经二极管不控整流向直流母线充电。
   - **对本课题的映射**：① 我们强调的“无扰恢复边界”可以直接对标工业界熟悉的 **SOA 范式**——给出“在什么 `(T_off, 切入相位, 母线电压裕度)` 范围内可以低风险自动重投，超出边界必须锁停”，而不是盲目鼓励重开；② UCG 机理解释了为什么高转速 COAST 下“电流在绕组里自由衰减”的简化模型会失效（向母线泵电抬高 `V_DC`，改变低边电流回路），也为后续把母线泵回电荷纳入评估指标提供了物理依据（注：属寒假候选深化项，当前 §5 预研模型仍按恒 `V_DC` 口径，边界见 §8）。
2. **半导体晶圆厂 SEMI F47 电压暂降：工业界正在为“切入相位”和“认证合格却现场跳机”改标准**
   - SEMI F47 是晶圆厂对设备的强制抗电压暂降标准（工作组含 Intel、Samsung、TI、ASML、AMAT 等）。据 [SEMI 2025-12 官方报道](https://www.semi.org/en/standards-watch-2025-dec/semi-voltage-sag-immunity-task-force-workshop-held-at-semicon-west)与 [2026 修订进展公告](https://www.semi.org/en/node/177786)，大量设备虽通过 F47 认证仍在真实电网扰动下跳机，20 多年来首次技术修订直指：**强制认证只测 0° 故障发生角（point-on-wave）**，而现场失效高度依赖切入相位与三相不对称暂降（三相事件占停机事故约 20%）。
   - **对本课题的映射**：工业现场用真金白银证明了**“单一固定相位测合格 ≠ 换个切入相位还能安全恢复”**，这正是本文 P2 强调切入电角度 `γ` 与相位分层实测的产业旁证。
   - **严格边界**：F47 针对 **200 ms–1 s 级交流电网暂降与整机 ride-through**，不等于 PWM 封锁 200 ms。本文只研究**数百 µs 到几 ms 级 PWM 中断与重投的底层局部切片**，**不声称解决或满足 SEMI F47 整机认证**。

### 1.6 灵魂拷问：“既然触发了保护，锁死停机、人工重启不就行了？”
- **锁停针对确定性损坏故障**（相间短路、持续过流、功率管击穿），本文完全赞同这类故障必须锁死——也从未把受控 COAST 等同于真实锁存 OCP。
- **无扰恢复面向瞬时非锁存扰动或允许重试的异常态**：例如母线/电网瞬时凹陷抖动、功率开关高 `dv/dt`（SLYT762 指出可达 10 kV/µs 量级共模瞬变）耦合干扰导致的瞬时误触发，且故障在极短时间内已自行消失。此时一刀切锁停会打断压缩机、机床或机器人连续工艺，盲目立即重投又有二次冲击。
- **本文的边界研究本身就是停机判据**：定量回答“什么条件下重投冲击可接受、超出什么边界绝不能自动重投”，比“一律锁停”或“无脑自动重试”更符合工程安全逻辑。

> **不夸大声明**：本课题聚焦的是 PWM 中断引起的**电流测量有效性与闭环恢复瞬态**问题，不是功能安全（STO/SIL/ASIL）认证问题，也不把 COAST/BKIN 拓扑扰动直接包装成真实过流保护全过程的等价复现。关于“为什么主实验选受控 COAST/BKIN 而不是硬撞真实 SEN_OCP”的成本与安全账，见 [`docs/roadmap.md`](docs/roadmap.md) 第 4 节。

---

## 2. 研究问题与三个核心命题

> **核心研究问题（RQ）**：当定时器硬件 Break（`BKIN`）或驱动器受控 `COAST` 使逆变器脱离正常 SVPWM 开关序列时，三低边电流测量在何种条件下仍然代表真实相电流、在何种条件下发生拓扑性映射失真？这种失真如何影响 PI 控制器状态，以及基于解析积分器预置的恢复策略能否在测量不确定度范围内显著降低恢复超调？

| 命题 | 内容 | 所需证据 |
|---|---|---|
| **P1** | 中断后的功率桥拓扑改变三低边分流到相电流的映射：**六管 Hi-Z** 呈「正半波保留、负半波削零」（`i_hat_x ≈ max(i_x, 0)`）；**三低边沟道导通** 时映射本身仍成立，失效主要来自正常开关期的采样窗口与换流时序 | 分段电路模型 + 电流探头真值与 ADC 原始采样同步对照 |
| **P2** | 中断期电流重构误差与 PI 更新策略共同决定积分器偏移方向与大小，且取决于切入中断时的电角度相位与中断时长（无量纲参数 `λ = R_s·T_off/L_s`、`γ = ω_e·T_off`） | 分段状态方程预测曲线 + 拓扑观测器误差界 + 电角度分层实测 |
| **P3** | 含电压矢量限幅的解析积分器预置（**策略 D，Bumpless Transfer**）相对 A/B/C 能改善恢复瞬态，且改善幅度须通过**测量不确定度显著性检验**（探头真值口径与 ADC 口径同时报告） | A/B/C/D 公平对照 + n≥10 重复测量 95% CI + GUM 不确定度预算 |

前置工作（自写 STM32F427 麦轮底盘速度环，独立仓库）：[stm32-chassis-control](https://github.com/Ricardo-Chen-123/stm32-chassis-control)。

---

## 3. 系统架构

<p align="center">
  <img src="docs/architecture.svg" alt="P1 系统架构：G474RE + DRV8323 SPI 三低边 + 策略 A/B/C/D + 拓扑观测器" width="1000">
</p>

| 角色 | 选型 | 关键约束 |
|---|---|---|
| 主控 MCU | **Nucleo-G474RE ×2**（一用一备，自购） | TIM1 6 路互补 PWM + `BKIN`/`AOE`/`OISx/OISxN`；ADC 注入组由定时器同步触发；排针避开 ST-LINK VCP 的 PA2/PA3 |
| 三相栅极功率板 | **BOOSTXL-DRV8323RS 或确认丝印为 `DRV8323S`/`DRV8323RS` 的 SPI 版三低边板** | **只买 SPI 版**（排除固定自动重试的 H 硬件版）；原板低边采样电阻约 **7 mΩ**（买前核 BOM/实测）；6x PWM 模式；详细收货核查见 [`hardware/README.md`](hardware/README.md) |
| 被控电机 | 24 V 级小功率 PMSM ×2 + 编码器角度反馈（自带编码器或 MT6701） | 排除 GM6020 / CyberGear 等内置闭环 CAN 黑盒；2804 小惯量云台电机须实时用编码器角度并控制转速下降影响 |
| 测量基准（借，不买） | 台架示波器、**电流探头**（相电流真值）、**高压差分探头**（浮动节点）、限流直流电源、LCR | 浮动高压节点严禁普通无源探头地夹直接夹接；首次上电限流 1–2 A 起步 |
| 已取消模块 | ~~FPGA（GW2A）电流环、AD7606、74LVC08A 外部总闸、G071RB 监督器、C620 黑盒基线、在线参数地图 R(T)/L(I)/ψ 与自标定~~ | 已从代码与仓库目录移除，不作毕设主线（FPGA 名义预算 0 h） |

---

## 4. 代码实现了什么（不是空壳）

### 4.1 固件控制层 `mcu/User/control/`
纯 C99 数学层，不 include 任何芯片头文件，可直接用 `zig cc` 在 PC 编译单测或编译成 DLL 与 Python 对拍。

| 模块 | 已实现内容 |
|---|---|
| `pi.c/.h` | `Pi_CalcUnsat`（只算 `u_unsat = Kp·e + I` 不动积分器）→ 外部圆限幅得 `u_applied` → `Pi_ApplyUpdate` **单次精确回代**（`integ += dt·(Ki·e + Kaw·(u_applied − u_unsat))`）；`Pi_PresetForTarget`（解析预置 `I_pre = clamp(v_target − Kp·e, ±out_limit)`）；`Pi_HoldOutput`（冻结期保持输出遥测不动积分器） |
| `foc_math.c/.h` | Clarke / Park / 反 Park / SVPWM / `Foc_LimitVoltageCircle` 圆限幅径向投影 |
| `foc_ctrl.c/.h` | `FocBridgeMode_t`（`NORMAL`/`HIZ`/`LS_ON`）与 `FocRecStrategy_t`（`A`/`B`/`C`/`D`）；策略 C 恢复沿从实际反馈值起步按可配速率斜坡逼近 `iq*`；策略 D 恢复沿以中断前最后正常圆限幅电压 `vd_hold/vq_hold` 做圆投影后解析预置；中断期观测器按桥拓扑节点电压 `v_x` 经 **10 个 10 µs 子步**积分并给出简化误差上界 |
| `config.c`、`motor_config.h` | 预研假设小 PMSM（`p=4`、`Rs=0.25 Ω`、`Ls=0.2 mH`、`ψf=0.015 Wb`——**假设值非实测**）与带宽法 PI 初值（默认 800 Hz 带宽、`f_ctrl=10 kHz`） |

**调用约定要点**：
- `FocInput_t.bridge_mode` 必须由底层按实际功率桥状态填入（例如 `BKIN` 后 `MOE=0` 且 `OIS` 配置决定是 `HIZ` 还是 `LS_ON`），不能只凭「发了 COAST 命令」臆测。
- 中断期间 `out->vd_v / vq_v / duty` 是**控制器指令值 `v_PI*`**，不代表桥端实际电压 `v_bridge`；策略 D 只保证恢复沿 **`v_PI*` 连续**，不保证 `v_bridge` 连续。
- `FocCtrl_SetRecovery(c, strategy, ramp_rate_a_per_s, obs_use_for_recovery)`：默认 `obs_use_for_recovery=0`，即观测器只作监测对照，不接管闭环反馈；置 1 时策略 D 恢复沿的 `e+` 改用观测器电流计算（用于验证电压指令连续性对 `e+` 误差的免疫性）。
- 中断主矩阵固定 **`AOE=0`**、`OISx=OISxN=0`（Hi-Z 对照）；`AOE=1` 仅作低能量扩展对照。

### 4.2 保留的固件服务层与上位机
- `mcu/User/service/`：双缓冲参数 `srv_param`（带 `revision`）、故障锁存 `srv_fault`、seqlock 快照 `srv_snapshot`、串口命令 `srv_cmd`、JustFloat 6 通道遥测 `srv_telem`。`srv_cmd`/`srv_telem` 在 ADC 未接入时输出 NaN，**不伪造数据**。
- `mcu/User/app/`：状态机与 1 ms 后台调度（原 `algo/` 自标定/自适应/自验证桩已删除，`CALIB` 枚举值保留兼容遥测编号，暂作 50 ms ADC 零偏自检窗口占位）。
- [`host/`](host/)：PySide6 桌面上位机 **v0.4.4**（实时波形、十字线/游标、滚轮缩放、历史回看与采集解耦、JustFloat/FireWater 混解、阶跃指标、PI 参数下发回读）。可从 [Releases](https://github.com/Ricardo-Chen-123/pmsm-current-loop/releases/latest) 下载 `PMSM_Host.exe` 离线体验演示模式；其「Bode 页」属早期频响自验证探索工具，不是 P1 主结果通道。协议见 [`host/README.md`](host/README.md)。

---

## 5. 预研仿真结果（模型口径，非实测）

参考脚本：[`simulation/scripts/pwm_interruption_sim.py`](simulation/scripts/pwm_interruption_sim.py)（纯 Python 标准库，相域三相星形模型 + 体二极管分段续流 + 10 µs 子步积分）。模型参数与 `motor_config.h` 预研默认值一致：`V_DC=24 V`、`Rs=0.25 Ω`、`Ls=0.2 mH`、`ψf=0.015 Wb`、`p=4`、500 rpm（`ωe=209.44 rad/s`，`T_off` 内近似恒 `ωe`）、`iq*=2 A`、`f_ctrl=10 kHz`、PI 800 Hz 带宽（`Kp=1.0053`、`Ki=1256.64`）、电压圆上限 `0.95·V_DC/√3 = 13.16 V`、体二极管 `V_F=0.8 V`、`R_leg=12 mΩ`。

自检全部通过（[`simulation/results/model_checks.json`](simulation/results/model_checks.json)）：半波削零整周期均值 = 1/2 解析关系验证通过；中断前稳态 `iq` 最大误差 `0.00000 A`；KCL 最大残差 `<1e-14 A`。

### 5.1 主对照：HIZ（COAST / `BKIN` 且 `OISx=OISxN=0`），`T_off = 2 ms`，n=16 电角度相位分层

中断期各策略反馈完全相同：ADC 重构 `iq` 平均偏差 `+0.035 A`，ADC 的 `iq` RMS 误差 **`0.2986 A`**，开环观测器 `iq` RMS 误差 **`0.6506 A`**。

| 策略 | 恢复电压跳变 `dv_jump`（均值±95%CI 半宽，V） | 探头真值峰值超调 `ΔI`（A，95%CI 半宽） | 超调范围 [min, max]（A） | 整定时间 `Tset`（ms） | 中断期积分器漂移 |
|---|---:|---:|---|---:|---:|
| **A 不冻结** | `7.2302 V` | **`+3.7718 ± 0.0665`** | 3.56 ~ 4.06 | `3.250 ms` (16/16) | 显著非零（约 +5.10） |
| **B 冻结积分器** | `2.1397 V` | **`+0.2834 ± 0.0211`** | 0.22 ~ 0.35 | **`1.588 ms`** (16/16) | `0.0000` |
| **C 冻结+100 A/s 斜坡** | `0.2338 V` | `+0.0006 A` | 0.0006（几乎无波动） | `20.269 ms` (16/16) | `0.0000` |
| **D 解析积分器预置** | **`0.0000 V`** | **`0.0000 A`（单调收敛、无超调）** | 0（本模型精度下） | `2.300 ms` (16/16) | `0.0000` |
| **D + 观测器给 `e+`** | `0.0000 V` | `0.0000 A` | 0 | `2.313 ms` (16/16) | `0.0000` |

**必须如实写进结论的取舍（不吹 D 全指标第一）**：
1. **D 赢在恢复电压指令连续性与零超调**：`dv_jump = 0`、无正向超调、恢复时间 `2.30 ms` 明显短于 A（3.25 ms）和 C（20.27 ms）。但**纯整定时间上 B（1.588 ms）略快于 D（2.30 ms）**——B 代价是恢复沿 `2.14 V` 的 `Kp·e+` 比例突跳和 `0.283 A`（95%CI ±0.021）超调。策略 D 用解析预置同时消掉了 B 消不掉的 `Kp·e+` 突跳。
2. **D 的电压指令连续性对 `e+` 来源误差天然免疫**：在线性区内 `u = Kp·e + (v_target − Kp·e) = v_target`，所以 `D` 与 `D_obs` 的恢复首拍电压跳变都为 `0`，整定时间几乎不变（2.300 vs 2.313 ms）；但观测器本身误差仍会影响后续动态，不可据此声称观测器可无条件接管反馈。
3. **短中断下低边 ADC 读数的 q 向 RMS 误差反而小于开环观测器**（2 ms 时 0.299 A vs 0.651 A；4 ms 时 0.234 A vs 0.562 A）。原因是中断期 ADC 在正半周仍测到真实电流，而开环观测器受反电势/参数/换流近似误差累积影响。这正是**观测器默认只监测、不默认接管闭环反馈**的直接证据。4 ms 观测器轨迹中 `97.5%` 样本落在所选简化参数集 `D` 给出的误差上界内（样本 40 点，覆盖率取决于 `D` 的选取，不是无条件保证）。
4. **正常态窄脉冲采样丢失不在本平均模型内**：模型在正常 SVPWM 期假设采样窗口有效，因此上表差异纯粹来自**中断拓扑**（Hi-Z 半波削零与续流物理），不是载波级窗口问题。

### 5.2 三低边沟道导通（LS_ON，`OISx=0, OISxN=1`）对照：测量没坏，电流被短路制动推高

`T_off = 2 ms`、500 rpm 下 LS_ON 的结果与 HIZ 截然不同：
- **分流测量本身仍有效**：三低边沟道导通时电流流经采样电阻，`iq` 的 ADC 偏差与 RMS 误差在模型中均为 `0`（验证了 P1 命题：映射不失效 ≠ 无后果）。
- **但物理上是主动短路（ASC）制动**：反电势驱动短路电流，中断结束边界 q 电流均值已达 **`10.80 A`**（初始给定仅 2 A）。因此四策略的「相对原给定 2 A 超调」都高达约 `8.94 A`——这是**中断拓扑产生的制动电流，不是恢复策略的超调**。扣除边界电流后（`dI_over_above_boundary_mean`），恢复后额外超调仅约 `0.136 A`（A/B 相同），`D` 的 `dv_jump` 仍为 `0`（B 为 `9.55 V`）。
- 策略 C 在 LS_ON 大边界电流下以 100 A/s 固定斜坡爬升，在 50 ms 观察窗内 **0/16 达到整定带**（CSV 中 `t_set_mean_ms = nan`），再次说明 C 对斜坡速率选择高度敏感。
- **安全红线**：ASC 实验只允许低速、低母线电压、限流电源、短窗口，首次从静止/极低速开始，禁止高速大反电势下直接三低边短接。

### 5.3 中断时长扫描（`T_off` sweep，HIZ）与无量纲参数

| `T_off` | `λ = Rs·T_off/Ls` | `γ = ωe·T_off` (rad) | A 超调（A，均值） | A 积分器漂移 | B 超调（A） | D 超调（A） | D `Tset`（ms） |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.2 ms | 0.25 | 0.042 | 0.5334 | 0.385 | 0.2926 | 0.0000 | 2.325 |
| 1 ms | 1.25 | 0.209 | 1.9658 | 2.509 | 0.2774 | 0.0000 | 2.281 |
| 2 ms | 2.50 | 0.419 | 3.7718 | 5.097 | 0.2834 | 0.0000 | 2.300 |
| 4 ms | 5.00 | 0.838 | 6.4050 | 9.041 | 0.3006 | 0.0000 | 2.344 |

A 的超调随 `T_off`（即 `λ`）单调增长，与中断期积分器单向充电一致；B 与 D 的超调基本与时长解耦，但 B 残留固定比例电压跳变，D 保持电压连续。

### 5.4 结果图（由脚本直接生成 SVG）

| 图 | 内容 |
|---|---|
| [`simulation/figs/main_overshoot_vs_inj_angle.svg`](simulation/figs/main_overshoot_vs_inj_angle.svg) | HIZ 下不同电角度切入相位的恢复超调（A 约 3.56–4.06 A 呈相位波动，B 约 0.22–0.35 A，C/D 贴近 0；LS_ON 因 ASC 边界偏移约 +8.94 A 压扁纵轴且不随相位变化，未混入此图） |
| [`simulation/figs/duration_sweep_overshoot.svg`](simulation/figs/duration_sweep_overshoot.svg) | HIZ `T_off` 扫描超调曲线（A/B/D 均值，带 95% CI 误差棒） |
| [`simulation/figs/observer_vs_adc_4ms_B.svg`](simulation/figs/observer_vs_adc_4ms_B.svg) | 4 ms HIZ 下（策略 B）观测器 `iq`、ADC 重构 `iq` 与探头真值轨迹对照，横轴以中断开始时刻为零点（0–4 ms 为中断窗，红虚线标起止） |

完整模型边界、CSV 字段定义与复现方法见 [`simulation/README.md`](simulation/README.md)。

---

## 6. 复现命令

### 6.1 参考仿真与 C/Python 逐拍对拍（无需 MATLAB）
默认 `python` 即可跑仿真（**只用标准库**，无需 numpy/matplotlib）；对拍脚本需要本机有 `zig` 编译器（脚本会自动在常见路径查找，找不到则跳过并明确提示）。

```bash
# 相域分段模型主矩阵 + T_off 扫描 + 观测器对照 + 自检 → 重写 simulation/results 与 figs
python simulation/scripts/pwm_interruption_sim.py
python simulation/scripts/pwm_interruption_sim.py --f-ctrl 20000   # 改控制频率做敏感性

# 把真实 C 代码（config/foc_math/pi/foc_ctrl）编译成临时 DLL，与 Python 模型逐拍对拍 12,000 tick
python simulation/scripts/crosscheck_c_model.py

# 重新生成 docs/architecture.svg
python docs/make_arch.py
```

### 6.2 PC 单元测试（在 `mcu/` 目录执行）
```bash
mkdir -p tests/out
zig cc -std=c99 -Wall -Wextra -Werror -O2 -IUser/config -IUser/control -IUser/service \
  tests/test_foc_math.c User/config/config.c User/control/foc_math.c User/control/pi.c \
  User/control/foc_ctrl.c User/service/srv_param.c User/service/srv_snapshot.c \
  -lm -o tests/out/test_foc_math.exe
tests/out/test_foc_math.exe        # 期望：55 checks, 0 failed

zig cc -std=c99 -Wall -Wextra -Werror -IUser/config -IUser/app -IUser/service \
  tests/test_srv_cmd.c User/service/srv_cmd.c User/service/srv_param.c User/config/config.c \
  -o tests/out/test_srv_cmd.exe
tests/out/test_srv_cmd.exe         # 期望：ALL 34 checks PASSED
```
Windows 本机 zig 不在默认 PATH 时，可用 `C:\zig\zig-x86_64-windows-0.16.0\zig.exe` 替代 `zig`。Keil 工程在 `mcu/MDK-ARM/pmsm_cubemx.uvprojx`（AC5），详见 [`mcu/README.md`](mcu/README.md)。

---

## 7. 理论模块、实验设计与校历路线

| 文档 | 内容 |
|---|---|
| [`docs/theory_and_experiments.md`](docs/theory_and_experiments.md) | 三个理论硬模块（Bumpless 预置与限幅、拓扑观测器与误差上界、GUM 不确定度与显著性检验）、精确极性/状态方程、三类误差区分、阶段 I/II 实验矩阵与 45 h 台架机时预算、预注册剔除规则、已核实文献与手册 |
| [`docs/roadmap.md`](docs/roadmap.md) | 按真实校历与实习约束的 P1 路线（期末冲刺 → 泉州寒假 Track 1/2 → 4 月中下旬采购 → 5/8–6/10 Gate 1 → 9/20 Gate 2 → Sem7 前 Gate 3 → 正式 6568 400 h 分配） |
| [`hardware/README.md`](hardware/README.md) | P1 采购 BOM、DRV8323 SPI 版 5 项收货核查、`R_sh`/`CSA_GAIN`/`SEN_OCP` 量级核算、探头与 ASC 安全红线 |
| [`simulation/README.md`](simulation/README.md) | 参考模型方程、分段续流与数值细节、输出 CSV/JSON/SVG 说明与模型局限 |
| [`mcu/README.md`](mcu/README.md)、[`mcu/User/README.md`](mcu/User/README.md) | 当前 F427 迁移前工程骨架的引脚/编译/单测说明，六层代码职责，G4 迁移改造清单与 CubeMX 重生成铁律 |

**三个不可延期的硬门槛（Go / No-Go）**：
- **Gate 1（2027-06-10）**：G4 6 路互补 PWM/死区示波器确认、ADC 同步触发、零偏与极性校准、`id=0` 电流环稳定 10 分钟、`nFAULT→BKIN` 硬件关断与 SPI `COAST` 可重复 Hi-Z。未过则砍光 FPGA/复杂 CBC-retry 主线，退回保底包。
- **Gate 2（2027-09-20，暑期无课期最后一天）**：真机 FOC 可重复、ADC vs 电流探头误差量级明确、`BKIN` 关断与恢复 ≥10 次一致、CBC=0/1 行为确认或证伪、A/B/C/D 四策略低压可运行。
- **Gate 3（Sem7 前，2028 秋）**：实验流程脚本化与不确定度预算表齐备后**冻结研究范围**，sem7–8 不加新硬件、不加新自变量维度，只做正式重采、统计与论文。

---

## 8. 边界与「明确不声称的事」

1. **COAST ≠ 真实过流保护（OCP）**：SPI `COAST` 是干净、可重复、激励时刻与时长精确已知的**受控 Hi-Z 拓扑扰动基准**；真实 `SEN_OCP`/`nFAULT` 有去毛刺、CBC、`tRETRY` 与锁存状态机，只作条件性扩展验证，不是 P1/P2/P3 成立的必要条件。
2. **`BKIN` 不天然等于 `COAST`**：引脚与桥臂状态受 `OISx/OISxN`、`OSSI/OSSR`、极性、6x/3x/1x PWM 模式、`MOE` 共同决定；未经验证的「6 路全低」禁止当作通用安全解锁状态。
3. **SP 注入严禁进入闭环采样可信度实验**：`SEN_OCP` 比较器与 CSA 共用 `SPx`，注入会污染 `V_SPx−V_SNx` 制造假电流。SP 注入只允许用于开环/不接闭环的驱动器保护状态机表征。
4. **Hi-Z 下严禁 `i_c = −(i_a + i_b)` 第三相重构**：负半周电流经上管体二极管流向母线、绕过低边分流电阻，三相估计之和不为零。同时负半周向母线泵能可能抬升 `V_DC`（电源不能吸收回馈电流时须监控母线电压）。
5. **不使用功能安全话术**：不提 *STO / SIL / ASIL* 或 IEC 61800-5-2 / ISO 26262 合规，不跟硬件比较器拼关断速度。统一术语：*PWM interruption / bridge-state override / current measurement validity / bumpless recovery*。
6. **不冒充首创、不外推过度**：正常 SVPWM 下的低边窗口管理与无效通道重构在 ST MCSDK / TI InstaSPIN 中已成熟，本文不重复发明；24 V 小功率三低边台架的超调安培数与整定毫秒数只对实测平台与运行点负责，跨工况用 `λ`、`γ` 辅助讨论。
7. **不与高速 ASC 容错或 SEMI F47 整机认证混同**：引用车规 ASC 退出瞬态文献只为证明“安全态回切瞬态冲击”是真痛点，本文不做高速退磁抑制与多步短路过渡控制；引用 SEMI F47 只为佐证“切入相位敏感性与现场恢复失效”，不声称满足其 200 ms–1 s 整机 ride-through 指标。当前预研模型在 COAST 下按理想恒 `V_DC` 处理，高速反电势超母线（UCG 泵压区）的精确物理过程须另行建模或排除在该简化结论之外。
8. **版权边界**：本仓库不含任何 RoboVigor 战队内部代码；`mcu/` 中 `Core/` 与 `Drivers/` 为 ST 官方 CubeMX/HAL/CMSIS 生成与分发文件，`User/` 为本人自写代码。

---

## 9. 仓库结构与历史说明

```
simulation/            P1 分段续流参考仿真脚本、C/Python 对拍脚本、结果 CSV/JSON 与 SVG 图
mcu/                   CubeMX + HAL 工程（当前 .ioc 为 F427IIH6 迁移前骨架；User/control 与 service 平台无关可复用）
host/                  PySide6 桌面上位机 v0.4.4（源码、构建脚本与使用说明）
hardware/              P1 目标硬件 BOM、选型核查与安全说明（尚未采购搭建）
docs/                  架构图脚本与 SVG、理论/实验设计文档、按校历的路线图
```

**历史一行说明**：2026-12-23 至 2026-12-27 本仓库曾按「STM32F427 + Gowin GW2A-18 异构平台自标定/自适应/自验证电流环」方向建设；经文献与实验风险复核，自 2027-01-01 起方向收敛为上述 P1 主题，FPGA、`algo/` 自标定桩、`bsp_can`（C620）与早期 Level 1 频响仿真文件已移除。早期实现可从 git 历史（如标签 `host-v0.4.4`、commit `1d6a563`）查阅，仓库不做 force-push 改写历史。

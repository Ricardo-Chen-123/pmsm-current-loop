# PMSM Current Loop · MCU + FPGA

**Self-commissioning, adaptive, and self-validating current control for a PMSM drive on a heterogeneous STM32F427 + Gowin GW2A-18 platform.**
异构 MCU+FPGA 平台上的自标定、自适应与自验证 PMSM 电流环（本科毕业设计，进行中）。

> 本仓库按模块组织，一边做一边公开：每个模块一个目录，做完了就更新状态。
> 前置工作（自写 STM32F427 麦轮底盘速度环）：[stm32-chassis-control](https://github.com/Ricardo-Chen-123/stm32-chassis-control)

---

## 为什么做这个

把 FOC 电流环的 PI 参数手调出来不难，难的是回答三个问题：

1. **上电什么都不知道时，驱动器能不能自己把参数测出来？**（ADC 偏置/增益、电角度零点、R(T)、Ld/Lq(I)、ψ）
2. **工况变了（磁饱和 L 降 20–40%、温升 R 涨 30–50%）环路还稳不稳，能不能自己跟着调？**
3. **它自己报出来的带宽/相位裕度，可信吗？误差有多大、什么时候会失效？**

本项目的路线是把 `标定 → 参数地图 → 增益调度/自适应 → 板载自验证 → 误差预算 → 稳定边界` 做成一条可复现的量化链，在 MCU（智能层）和 FPGA（硬实时层）上拆开实现，并把失效边界如实写出来。

| 层 | 硬件 | 职责 |
|---|---|---|
| MCU（智能层） | STM32F427 | 标定、参数辨识、参数地图、自适应增益、扫频自验证、遥测与报告 |
| FPGA（硬实时层） | Gowin GW2A-18 | Clarke/Park、电流 PI、SVPWM、带死区 PWM、逐周期保护、延迟计数 |
| 采样 | AD7606（8ch 16-bit 同步） | 相电流 + 母线电压 |
| 执行器 | 带磁编码器的云台电机 + 带电流采样的三相功率级 | 被控对象 |
| 黑盒基准 | C620 电调 + M3508 | 对照 |

<p align="center">
  <img src="docs/architecture.png" alt="系统架构：STM32F427 智能层 + GW2A-18 硬实时层" width="920">
</p>

---

## 模块进度

| # | 模块 | 目录 | 状态 |
|---|---|---|---|
| 0 | 动力学+控制建模与仿真（离散 z 域模型、稳定边界、PM、扫频自验证、误差预算、抗饱和、采样延迟） | [`simulation/`](simulation/) | ✅ Level 1 完成（电压源模型 + 12-bit 量化） |
| 1 | 前置标定（ADC 偏置/增益、电角度零点、死区前馈） | — | ⏳ 计划中 |
| 2 | 参数地图 R(T) / Ld,Lq(I) / ψ | — | ⏳ 计划中 |
| 3 | MCU 电流环实现（F427IIH6，CubeMX + HAL 工程） | [`mcu/`](mcu/) | 🚧 P0+P1 完成 + P2 PWM 草案（2026-12-27 改为 **CubeMX 标准工程** `pmsm_cubemx.ioc`）：七层代码放在 `mcu/User/` 独立目录（重生成不覆盖），启动经 `App_Boot()` 接入 `main.c` USER CODE 区；七层双缓冲参数、故障锁存、seqlock 快照、状态机/调度、FOC 数学层（PC 42 项通过）、TIM1 单端 PWM（A 板 PA8/PA9/PE13，热路径寄存器直写，上电默认 MOE=0 关断），Keil 0 错 0 警告；已配 CMSIS-DAP；ADC/编码器与电流环中断待接入；架构问答见 [docs/p0_p1_architecture_qa.md](docs/p0_p1_architecture_qa.md) |
| 4 | 自验证（d 轴正弦注入 → 整周期 DFT → Bode / PM / 等效延迟） | `simulation/`（仿真版） / `mcu/`（板载版） | 🚧 仿真版已完成并通过解析核对，板载版待做 |
| 5 | 自测误差预算（注入幅值、窗长泄漏、量化、抖动） | `simulation/` | ✅ 仿真版 v0 |
| 6 | 稳定边界（L/R 失配下的 k_crit、PM、Ms、GM 与多交越） | `simulation/` | ✅ 仿真版完成（四工况；单交越，Ms ≤ 1.34） |
| 7 | FPGA PL 电流环 | [`fpga/`](fpga/) | ⏳ 计划中（GW2A-18；Tang Nano 20K 仅作学习板） |
| 8 | 硬件平台（功率级 + AD7606 + 云台电机） | [`hardware/`](hardware/) | ⏳ 采购/搭建 |
| 9 | 实测闭环与对比（自适应 vs 固定 PI） | — | ⏳ 计划中 |
| 10 | 上位机（Windows 桌面 exe：实时波形 / 参数阶跃 / Bode 频域自验证） | [`host/`](host/) | 🚧 v0.4.4（单文件 exe 免安装，PySide6 纯自绘）：十字虚线读数、Simulink 免修饰键拖拽游标、分区滚轮缩放（X轴调X/Y轴调Y/图内锚点双向缩放）+ 左键二维拖动波形、示波器式 STOP 与视图回看彻底解耦（拖时间轴或拖波形回看绝不自动暂停或恢复采集；运行中回看时新数据照常采集，拉回最右恢复跟随，STOP 只能显式点「继续」/「回到最新」解除）+ VOFA+ 零点相对时间轴（紫色零刻度线可拖动调水平位置且不暂停采集，0 恒为最新数据时刻、右侧无未来数据）、≥5 分钟大容量缓存（360 万点/通道 + 块极值摘要抽稀）与精简单行工具栏 UI，阶跃页「实时跟随」一键复位 2 s 窗与自动 Y 且不暂停演示；PI 参数下发回读 + 阶跃 σ/tr/ts 自动算；JustFloat 与文本/日志混解 + Bode 面板（PM/GM/带宽），待 A 板上板联调 |

---

## 文档与计划

| 文档 | 内容 |
|---|---|
| [`docs/roadmap.md`](docs/roadmap.md) | 按真实校历的阶段计划（期末前 / 寒假 FPGA / 开学后闭环 / 五一后联调）、决策点与顺延原则 |
| [`docs/current_loop_theory_map.md`](docs/current_loop_theory_map.md) | 电流环“五张考卷”：建模 / 分析 / 设计 / 辨识 / 实现，每张的验收标准与仓库落点；含机械对象辨识延伸 |
| [`docs/p0_p1_architecture_qa.md`](docs/p0_p1_architecture_qa.md) | 七层架构四道练习题参考答案 |
| [`docs/c620_baseline_test.md`](docs/c620_baseline_test.md) | C620 + M3508 黑盒基线测试方案 |

> 延伸阅读（公众号「电机控制算法笔记」）：[M06 频域分析合集](https://mp.weixin.qq.com/mp/appmsgalbum?__biz=MzYyMzg3OTE4NA==&action=getalbum&album_id=4816058934312779784)（Bode / 裕度 / 四通道）、[M08 系统辨识合集](https://mp.weixin.qq.com/mp/appmsgalbum?__biz=MzYyMzg3OTE4NA==&action=getalbum&album_id=4826184397710376966)（激励设计 / H1+相干 / 机械对象，做速度环时再用；见 roadmap C5）。

---

## 已完成的核心结果（仿真 Level 1）

被控对象近似 `1/(0.001s+2)`（R=2 Ω, L=1 mH），Ts=100 µs，离散 PI + 1 拍延迟 + ZOH，精确特征值求根。

**1. 稳定边界 `k_crit`（Kp、Ki 同乘系数 k）**

| 工况 | k_crit（精确） | 相对基线 | 实测（Simulink 复验） |
|---|---|---|---|
| 基线 | 5.78304 | — | 5.783 |
| L −25% | 4.53342 | −21.6% | 4.5337 |
| L +25% | 7.02914 | +21.6% | 7.03 |
| R +40% | 6.09635 | +5.4% | 6.097 |

→ **L 的失配敏感度约为 R 的 6.4 倍**；而且 `PM(k=1)` 高 ≠ 离边界远（L−25% 的 PM 比基线还高，却最早失稳）。

**2. 相位裕度与自验证**

- 基线 PM = 71.63° @ 287.8 Hz；L−25% 77.69° @ 324.7 Hz；L+25% 66.80° @ 261.1 Hz；R+40% 83.51° @ 227.4 Hz
- d 轴正弦注入 → 整周期 DFT 得闭环 T → `L = T/(1−T)` → 反推 PM：**71.55°**（解析 71.63°）
- −3 dB 带宽 433.5 Hz（解析 433.40 Hz）；高频相频斜率读出等效延迟 **1.80 Ts**（交越相位法）
- **环路裕度（Ms / GM / 交越数）**：四工况均单交越；基线 Ms=1.273、GM=15.24 dB@1647.8 Hz；L−25% 的 PM 虽最高（77.69°），但 Ms=1.340 最差、GM=13.13 dB 最小、k_crit 最低 → **PM 高 ≠ 离边界远**；L+25% 有轻微闭环峰 Mt=1.006；全部工况 Ms ≤ 1.34（< 1.7 常用门槛）

**3. 采样/反馈延迟（反馈支路 δ·Ts）**

- 闭环 `T = G / (1 + G·e^{−jωδTs})`：**延迟在反馈支路时幅度随 δ 增大、相位滞后反而减小**（+5.24°/Ts），但真实 PM 仍按 −10.36°/Ts 下降（71.63→69.04→66.45→63.86→61.27）
- 重要结论：直接 `L = T/(1−T)` 会把 1 Ts 延迟的 PM 损失 **低估一半**（66.7° vs 69.2°），必须先去旋转 `T′ = T·e^{−jωδTs}`；板载自验证要带延迟补偿

**4. 自测误差预算（12-bit ADC ±12 A / PWM ±12 V）**

- 注入幅值 A ≥ 0.05 A 时带宽/相位误差 ≤ 0.6%；A 接近 1–2 LSB 时出现量化极限环与假穿越；误差主导项 ADC 0.33% vs PWM 0.09%
- 非整周期 1.25 窗矩形窗泄漏 +0.53 dB/−14.5°，Hann 压到 0.1 dB；1 µs 抖动 @433 Hz = 0.16°

**5. 限幅与抗饱和（±6 V，1→6→1 A）**

- 无抗饱和：积分器累积 ≈565 V，恢复 ≈75 ms，下冲 0.5 A
- 输出钳位：恢复 ≈3 ms；back-calculation Kb=1 几乎无效，Kb=1000 才有效

详见 [`simulation/notes/Level1_实验记录_2026-12-23.md`](simulation/notes/Level1_实验记录_2026-12-23.md)。

---

## 仓库结构

```
simulation/            Simulink 模型 + 纯 Python 复算脚本 + 结果 + 图 + 实验记录
  models/              current_loop_L1 / _mis / _aw / _sync (.slx)
  scripts/             verify_L1_discrete.py（精确特征值/边界）、pm_vs_k.py、loop_margins.py（Ms/GM/多交越）、sweep_dft.py（扫频+DFT+误差预算）
  results/             pm_vs_k.csv、sweep_dft.csv、loop_margins.csv
  figs/                Bode、PM vs k、各项扫频/失配/延迟截图
  notes/               Level1_实验记录_2026-12-23.md
mcu/                   STM32F427IIH6 CubeMX+HAL 工程（.ioc + Keil AC5 七层工程，0 Error 0 Warning；P0+P1+P2 草案，含 tests/ PC 单测）
host/                  桌面上位机（PySide6 单文件 exe，pyserial 直连串口，源码 + 构建脚本）
fpga/                  GW2A-18 工程（计划中）
hardware/              功率级 / AD7606 / 电机 / 测量（计划中）
docs/                  架构图、实测波形、C620 对照方案、P0/P1 架构问答、理论地图（五张考卷）、路线图
```

## 复现（仿真线）

```bash
python simulation/scripts/verify_L1_discrete.py     # k_crit 精确值 + 四工况
python simulation/scripts/pm_vs_k.py                # PM vs k 曲线 → results/pm_vs_k.csv + figs/
python simulation/scripts/loop_margins.py           # Ms / GM / Mt / 多交越 → results/loop_margins.csv
python simulation/scripts/sweep_dft.py              # d 轴扫频 + 整周期 DFT + 误差预算
```

仅依赖标准库（matplotlib 可选，SVG 图由脚本直接输出）。

上位机（Windows）：从 [Releases](https://github.com/Ricardo-Chen-123/pmsm-current-loop/releases/latest) 下载 `PMSM_Host.exe` 双击运行 → 点「演示模式」可离线看 10 kHz 电流环模型（十字线、拖拽游标、滚轮缩放、历史时间轴、阶跃指标与 Bode 扫频全可体验）；接线后选 COM 口点「连接串口」。协议、接线与源码见 [`host/README.md`](host/README.md)。

Simulink 模型用 R2019b 以上打开即可（ode4，FixedStep 1e-5，Sine Wave Frequency 单位为 rad/s）。

## 实测动机（来自底盘速度环的对照数据）

**试验平台：C620 电调 + M3508 减速电机（与底盘四轮同款；C620 内部自带 FOC 电流环，本组实验均为其上层 1 kHz 速度环，非自研电流环）。**

> C620 + M3508 作为对照组的完整测试项（静态标定、阶跃、扫频带宽、饱和恢复、纹波/THD、温漂、可选负载扰动与零速建流）、记录字段与对照指标表见 [`docs/c620_baseline_test.md`](docs/c620_baseline_test.md)。以下 Ki 四档只属**黑盒基线现象**，不纳入电流环对照。

固定 Kp=2.25、纯 PI、1 kHz 速度环（C620 内部电流环）下，只升 Ki 的实测波形（VOFA+，通道 `cur[0]`，即 PID 输出经限幅后的指令，非 C620 回传实际电流）：

| i | 波形特征 | 试验现象（机体 / 电机） |
|---|---|---|
| 0.03 | 连续运行 21 s 稳定，无发散趋势；稳态电流纹波约 10 Hz、幅值 ±0.11–0.14 A | 运行平稳，机体无明显异常振动与噪声 |
| 0.05 | 阶跃指令下超调约为 i=0.03 时的 2 倍（约 ±1000 计数）；指令撤除后出现持续约 80–100 ms 的衰减振荡 | 阶跃瞬间机体出现短暂冲击；指令撤除后可感知约 0.1 s 的短时抖动 |
| 0.07 | 呈欠阻尼特性，扰动后以 10–15 Hz 缓慢衰减，调节时间延长 | 机体出现低频晃动，伴随较低频噪声，随后自行衰减 |
| 0.1 | 满幅阶跃指令下进入等幅极限环，频率约 28 Hz，持续约 1.3 s（约 37 个周期）；控制器输出在 ±4000 计数限幅间饱和切换；指令归零后振荡立即消失 | 机体出现持续、可明显感知的高频振动与周期性噪声，轮系往复抖动；指令归零后振动与噪声同时消失 |

### 各档实测波形

<p align="center">
  <img src="docs/chassis_ki0.03.png" alt="Ki=0.03 长时间运行波形" width="760">
</p>

> **i=0.03** 长时间运行（横轴 2.487 s/div，总跨度约 33 s，稳态段约 21 s）：稳态均值 +130 计数、纹波峰峰 170–230 计数（约 ±0.11–0.14 A）、主频 9–11 Hz；21 s 内无趋势性增长或衰减。

<p align="center">
  <img src="docs/chassis_ki0.05.png" alt="Ki=0.05 满量程往返波形" width="360">
</p>

> **i=0.05** 满量程往返（下推→松手→上推→松手；截自 0.03/0.05 同屏对比右半段，横轴 5.43 s/div）：阶跃尖峰约 ±1000 计数（下推 −1006、松手 +955、上推 +955、松手 −709），约 80–100 ms 衰减；稳态纹波与 i=0.03 同量级。

<p align="center">
  <img src="docs/chassis_ki0.03_vs_0.05.png" alt="i=0.03 与 i=0.05 同屏对比" width="760">
</p>

> 同屏对比（横轴 5.43 s/div）：左为 i=0.03 长跑（均值 +142、带宽 160 计数），右为 i=0.05 满量程往返（尖峰 ±1000，过冲约为 0.03 的 2 倍）。

<p align="center">
  <img src="docs/chassis_ki0.07.png" alt="Ki=0.07 欠阻尼衰减波形" width="760">
</p>

> **i=0.07** 满量程阶跃（横轴 851 ms/div）：多段阶跃后呈欠阻尼振荡，首峰约 ±1100–1900 计数，频率 10–15 Hz，数秒缓慢衰减，全程未触限幅。

<p align="center">
  <img src="docs/chassis_ki0.1.png" alt="Ki=0.1 极限环波形" width="760">
</p>

> **i=0.1** 满杆指令（横轴 251 ms/div）：等幅极限环约 28 Hz、约 37 个周期 / 1.3 s，输出峰峰 ≈8000 计数（±4000 计数限幅间饱和切换）；松杆指令归零后振荡立即消失（末尾平直段）。此前一张“手动刹停”截图已作废，不再作为 0.1 的结论依据；振荡是被限幅钳住的极限环，不是发散。
> 松杆后回 0 干脆，来自输入侧 `DBUS_Norm()`：中位 1024±30 死区直接输出 0，raw 超出 100–1947 也返回 0；离开死区后按 `(raw−1024)/660` 归一化到 ±1，再 ×1.5 作为速度指令。推杆是满幅阶跃，松杆即 0。

> 说明：① 试验平台均为 C620 + M3508，全部曲线为 `cur[0]`（PID 输出限幅后的指令值），非 C620 回传的实际电流；② 各档激励方式（长跑 / 满量程往返 / 多段阶跃 / 满杆）与横轴缩放不同，只作“i 增大 → 阻尼下降 → 极限环”的趋势对照，不作严格的定量衰减率比较；③ 试验现象栏为现场定性记录（目视机体振动、听觉噪声及手持振感），定量结论以波形测量为准。

稳定上界被框在 `0.07 < i* < 0.1`，且限幅从 4000 改到 10000 后整定窗口还会漂——这就是“固定参数不够、需要自适应 + 知道边界”的直接动机。

---

## 边界与限制（如实写）

- 仿真 Level 1 用的是电压源对象近似 `1/(0.001s+2)`，不含磁饱和/温升的真实物理模型，失配靠改 R/L 数值模拟
- 量化误差预算只做了 12-bit ADC/PWM 的静态模型，未含真实采样保持电路噪声
- 底盘的实测是速度环（1 kHz、下层有 C620 电流环），不能数值对照，只作为定性动机
- 本项目不开源任何 RoboVigor 战队内部代码；`mcu/` 仅含 CubeMX 生成的 ST 官方 HAL + CMSIS 驱动和本人自写的应用层

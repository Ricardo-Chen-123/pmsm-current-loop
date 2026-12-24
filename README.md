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
| 3 | MCU 电流环实现（F427，SPL 裸机工程） | [`mcu/`](mcu/) | 🚧 工程骨架就绪（清掉战队底库与底盘模块 DBUS/Chassis/Motor/GPIO，只留 ST StdPeriph + 单电机电流环底座（CAN 保留备用），编译 0 错 0 警告），外设驱动待加 |
| 4 | 自验证（d 轴正弦注入 → 整周期 DFT → Bode / PM / 等效延迟） | `simulation/`（仿真版） / `mcu/`（板载版） | 🚧 仿真版已完成并通过解析核对，板载版待做 |
| 5 | 自测误差预算（注入幅值、窗长泄漏、量化、抖动） | `simulation/` | ✅ 仿真版 v0 |
| 6 | 稳定边界（L/R 失配下的 k_crit 与 PM 敏感度） | `simulation/` | ✅ 仿真版完成（四工况） |
| 7 | FPGA PL 电流环 | [`fpga/`](fpga/) | ⏳ 计划中（GW2A-18；Tang Nano 20K 仅作学习板） |
| 8 | 硬件平台（功率级 + AD7606 + 云台电机） | [`hardware/`](hardware/) | ⏳ 采购/搭建 |
| 9 | 实测闭环与对比（自适应 vs 固定 PI） | — | ⏳ 计划中 |
| 10 | 上位机（Windows 桌面 exe：串口波形 / 记录 / 命令下发） | [`host/`](host/) | 🚧 v0 完成（PySide6 单文件 exe 约 36 MB，免安装；演示模式 + CSV 导出），待与板端协议联调 |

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
  scripts/             verify_L1_discrete.py（精确特征值/边界）、pm_vs_k.py、sweep_dft.py（扫频+DFT+误差预算）
  results/             pm_vs_k.csv、sweep_dft.csv
  figs/                Bode、PM vs k、各项扫频/失配/延迟截图
  notes/               Level1_实验记录_2026-12-23.md
mcu/                   STM32F427 裸机 SPL 工程（Keil AC5，0 Error 0 Warning）
host/                  桌面上位机（PySide6 单文件 exe，pyserial 直连串口，源码 + 构建脚本）
fpga/                  GW2A-18 工程（计划中）
hardware/              功率级 / AD7606 / 电机 / 测量（计划中）
```

## 复现（仿真线）

```bash
python simulation/scripts/verify_L1_discrete.py     # k_crit 精确值 + 四工况
python simulation/scripts/pm_vs_k.py                # PM vs k 曲线 → results/pm_vs_k.csv + figs/
python simulation/scripts/sweep_dft.py              # d 轴扫频 + 整周期 DFT + 误差预算
```

仅依赖标准库（matplotlib 可选，SVG 图由脚本直接输出）。

上位机（Windows）：从 [Releases](https://github.com/Ricardo-Chen-123/pmsm-current-loop/releases/latest) 下载 `PMSM_Host.exe` 双击运行 → 点「演示模式」可离线看内置阶跃响应；接线后选 COM 口点「连接串口」。协议、接线与源码见 [`host/README.md`](host/README.md)。

Simulink 模型用 R2019b 以上打开即可（ode4，FixedStep 1e-5，Sine Wave Frequency 单位为 rad/s）。

## 实测动机（来自底盘速度环的对照数据）

固定 Kp=2.25、纯 PI、1 kHz 速度环（C620 内部电流环）下，只升 Ki 的实测波形：

| i | 现象 |
|---|---|
| 0.03 | 长跑 21 s 稳定，稳态纹波 ~10 Hz、±0.11–0.14 A |
| 0.05 | 推杆过冲翻倍（±1000 计数），松手 80–100 ms 振铃 |
| 0.07 | 欠阻尼慢衰减（10–15 Hz） |
| 0.1 | 左摇杆前推到底（满杆指令）期间 ~28 Hz 极限环（约 37 周期 / 1.3 s），输出顶到 ±4000 限幅不收敛；松杆指令归零后回 0 |

<p align="center">
  <img src="docs/chassis_ki0.1.png" alt="底盘速度环 Ki=0.1 的 VOFA+ 实测波形" width="780">
</p>

> 图：Ki=0.1 的 VOFA+ 实测（251 ms/div）。实验操作为左摇杆前推到底后松开：满杆指令期间约 28.2 Hz、持续 ~1.3 s（~37 个周期），输出峰峰值 ≈ 8000 计数（±4000 限幅），松杆指令归零后曲线回 0（末尾那段即归零）。
> 此前一张“手动刹停”的截图已作废，不再作为 0.1 的结论依据；振荡是被限幅钳住的极限环，不是发散。
> 松杆后回 0 干脆，来自输入侧 `DBUS_Norm()`：中位 1024±30 死区直接输出 0，raw 超出 100–1947 也返回 0；离开死区后按 `(raw−1024)/660` 归一化到 ±1，再 ×1.5 作为速度指令。推杆是满幅阶跃，松杆即 0。

稳定上界被框在 `0.07 < i* < 0.1`，且限幅从 4000 改到 10000 后整定窗口还会漂——这就是“固定参数不够、需要自适应 + 知道边界”的直接动机。

---

## 边界与限制（如实写）

- 仿真 Level 1 用的是电压源对象近似 `1/(0.001s+2)`，不含磁饱和/温升的真实物理模型，失配靠改 R/L 数值模拟
- 量化误差预算只做了 12-bit ADC/PWM 的静态模型，未含真实采样保持电路噪声
- 底盘的实测是速度环（1 kHz、下层有 C620 电流环），不能数值对照，只作为定性动机
- 本项目不开源任何 RoboVigor 战队内部代码；`mcu/` 仅含 ST 官方 StdPeriph 驱动和本人自写的应用层

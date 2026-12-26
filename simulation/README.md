# simulation/ — 离散电流环建模、稳定边界与自验证（Level 1）

被控对象 `1/(0.001 s + 2)`（R = 2 Ω，L = 1 mH），Ts = 100 µs；前向欧拉 PI + 1 拍 Unit Delay + ZOH 对象（`a = e^{−R·Ts/L}`，`b = (1−a)/R`）。
Simulink 设置：ode4，FixedStep 1e-5，0.05 s。**注意 Sine Wave 的 Frequency 单位是 rad/s**（500 Hz → 3141.59）。

| 文件 | 内容 |
|---|---|
| `models/current_loop_L1.slx` | 基线：PI Kp=1.9 / Ki=3770，Step 3 A，无抗饱和 |
| `models/current_loop_mis.slx` | 参数失配（分母 `[0.00075 2]`，即 L−25%） |
| `models/current_loop_aw.slx` | 限幅 ±6 V，1→6→1 A 三段 Step，clamping 抗饱和 |
| `models/current_loop_sync.slx` | 采样/反馈延迟 sweep：反馈支路 Transport Delay（0.25–1.0 Ts），d 轴正弦注入 |
| `scripts/verify_L1_discrete.py` | 纯 Python 复算：四状态离散模型、Faddeev–LeVerrier 特征多项式 + Durand–Kerner 精确特征值求 `k_crit` |
| `scripts/pm_vs_k.py` | 扫频 + 二分求 PM，输出 `results/pm_vs_k.csv`、`figs/pm_vs_k.svg/.png` |
| `scripts/sweep_dft.py` | d 轴闭环扫频（50–2000 Hz）+ 整周期相关法 DFT → Bode、−3 dB 带宽、反推 PM、等效延迟；18 幅注入幅值误差预算 |
| `scripts/loop_margins.py` | 环路鲁棒性补算：四工况 `Ms`、`Mt`、`GM`、负实轴穿越、`|L|=1` 多交越检查、带宽与 `k_crit` 汇总 |
| `results/pm_vs_k.csv` | 四工况 PM vs k 数据 |
| `results/sweep_dft.csv` | 基线扫频 17 点（频率/幅值/相位/反推 L/PM） |
| `results/loop_margins.csv` | 四工况 PM / GM / Ms / Mt / 带宽 / 交越数 / k_crit |
| `notes/Level1_实验记录_2026-12-23.md` | 全部实验记录与推导（§1–§11，含纠错记录） |

## 主要结论（数字版）

- **k_crit（精确）**：基线 5.78304 / L−25% 4.53342 / L+25% 7.02914 / R+40% 6.09635；与 Simulink 手测（5.783 / 4.5337 / 7.03 / 6.097）一致
- **PM(k=1)**：基线 71.63°@287.8 Hz；L−25% 77.69°@324.7 Hz；L+25% 66.80°@261.1 Hz；R+40% 83.51°@227.4 Hz
- **环路裕度（k=1，`loop_margins.py`）**：四工况均**单交越**；基线 `Ms=1.273`、`GM=15.24 dB @1647.8 Hz`；L−25% 的 PM 最高（77.69°）但 `Ms=1.340` 最大、`GM=13.13 dB` 最小、`k_crit` 最低（4.533）→ **PM 高 ≠ 离边界远**；L+25% 有轻微闭环谐振峰 `Mt=1.006`；R+40% 带宽最低（266 Hz）。全部工况 `Ms ≤ 1.34`（< 1.7 常用门槛）
- **自验证**：扫频 DFT 反推 PM 71.55°、−3 dB 带宽 433.5 Hz（解析 433.40 Hz）、等效延迟 1.80 Ts
- **延迟在反馈支路**：`T = G/(1+G·e^{−jωδTs})`，幅度随 δ 增、相位滞后随 δ 减（+5.24°/Ts），真 PM 按 −10.36°/Ts 降；直接 `L=T/(1−T)` 会低估 1 Ts 延迟的 PM 损失一半 → 必须去旋转 `T′ = T·e^{−jωδTs}`
- **误差预算**：A ≥ 0.05 A 时误差 ≤ 0.6%；A ≈ 1–2 LSB 量化极限环/假穿越；非整周期 1.25 窗 +0.53 dB/−14.5°，Hann 窗压到 0.1 dB；1 µs 抖动 @433 Hz = 0.16°
- **抗饱和**：无抗饱和恢复 ≈75 ms（积分累积 ≈565 V）、钳位 ≈3 ms、back-calculation Kb=1 几乎无效 / Kb=1000 恢复 0.1029 s

## 复现

```bash
python scripts/verify_L1_discrete.py
python scripts/pm_vs_k.py
python scripts/loop_margins.py
python scripts/sweep_dft.py
```

脚本只用 Python 标准库（SVG 为手写，PNG 可由浏览器/Inkscape/Edge headless 转换）。

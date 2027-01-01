# simulation/ —— P1 中断态分段续流参考模型与 C/Python 对拍

本目录当前包含 P1（PWM 中断下的电流测量有效性与 FOC 恢复）的参考仿真与交叉验证脚本。
**全部结果均为模型预研（preliminary simulation），不是台架实测数据**，正式论文结果须在 G4 + DRV8323 SPI 台架重采。

> 旧方向（2026-12 自标定/稳定边界/扫频自验证 Level 1）的 Simulink `.slx`、频响脚本和旧图已从当前工作区移除（可在 git 历史 commit `1d6a563` / tag `host-v0.4.4` 中查阅）。寒假 Track 1 会在本机 MATLAB R2026a/Simulink 里按 [`../docs/theory_and_experiments.md`](../docs/theory_and_experiments.md) 重建分段开关状态模型，届时新增独立 `.slx` 与说明，不复用旧 Level 1 模型文件。

---

## 1. 文件与目录

```
simulation/
├── README.md                            # 本说明
├── scripts/
│   ├── pwm_interruption_sim.py          # 主仿真：纯 Python 标准库，无 numpy/matplotlib 依赖，直接出 CSV/JSON/SVG
│   └── crosscheck_c_model.py            # C 代码 DLL（zig cc -shared）与 Python Controller 逐拍对拍
├── results/
│   ├── main_topology_strategy_summary.csv  # 主矩阵汇总（HIZ / LS_ON × A/B/C/D，另含 HIZ/D_obs）
│   ├── main_topology_strategy_raw.csv      # 每个电角度分层样本的原始指标
│   ├── duration_sweep.csv                  # T_off = 0.2 / 1 / 2 / 4 ms 扫描（HIZ，A/B/D）
│   ├── observer_trace_4ms_B.csv            # 4 ms HIZ（策略 B）观测器/ADC/真值轨迹；时间列 `t_rel_inj_ms` 以中断开始为 0（中断区间 0–4 ms，记录 −2 至 +20 ms）
│   └── model_checks.json                   # 半波均值 1/2 解析核对、预热稳态误差、KCL 残差、观测器上界覆盖率与 honest_notes
└── figs/
    ├── main_overshoot_vs_inj_angle.svg   # 恢复超调 vs 切入电角度相位散点/分层图
    ├── duration_sweep_overshoot.svg      # T_off 扫描超调曲线（带 95% CI 误差棒）
    └── observer_vs_adc_4ms_B.svg         # 4 ms HIZ 下观测器、ADC 与探头真值口径轨迹对照
```

## 2. 复现命令

在**仓库根目录**执行：

```bash
# 主矩阵 + 时长扫描 + 4 ms 观测器对照 + 全部自检（只用 Python 标准库）
python simulation/scripts/pwm_interruption_sim.py

# 指定控制频率（默认 10000 Hz，与固件 CTRL_FREQ_HZ 一致）
python simulation/scripts/pwm_interruption_sim.py --f-ctrl 20000

# 用 zig cc 把 mcu/User/config/config.c 与 mcu/User/control/{foc_math,pi,foc_ctrl}.c 编译成 DLL，
# 与 Python Controller 在 8 组策略配置 × 1500 tick（NORMAL/HIZ/LS_ON 循环 + 谐波激励）下逐拍比对
python simulation/scripts/crosscheck_c_model.py
```

- `crosscheck_c_model.py` 通过 `ctypes` 镜像 C 结构体布局，比对 `vd/vq`、反馈 `id/iq`、`iq_ref`（含 C 斜坡值）、`obs_id/obs_iq/obs_bound`、两轴 `pi.integ` 和占空比。当前实测 **12,000 tick 全局最大绝对误差 `2.342e-05`**（容差 `2e-3`，float32 vs float64 差异）。
- Windows 下运行中的进程不会释放已加载 DLL，对拍脚本把 DLL 输出到系统临时目录 `tempfile.gettempdir()/p1_xcheck_build/p1_ctrl_<pid>.dll`（不污染仓库），并在每次启动时清理未被占用的旧 DLL。
- 对拍脚本会自动查找 PATH 或常见安装位置（如 `C:\zig\...\zig.exe`）下的 `zig`；找不到时打印 `SKIP` 并以 0 退出，不会伪造通过。

## 3. 参考模型方程与数值设定

### 3.1 被控对象（相域三相星形 SPMSM，`Ls = Ld = Lq`）
- 默认参数（与 `mcu/User/config/motor_config.h` 预研默认值一致，**假设值非实测**）：
  `V_DC = 24 V`、`Rs = 0.25 Ω`、`Ls = 0.2 mH`、`ψf = 0.015 Wb`、极对数 `p = 4`、`R_sh = 7 mΩ`、`R_leg = 12 mΩ`、体二极管压降 `V_F = 0.8 V`。
- 运行点：机械转速 500 rpm → `ωe = p·ωm ≈ 209.44 rad/s`，电角频率对应电周期 `Te ≈ 30 ms`；目标 `id* = 0`、`iq* = 2 A`；`f_ctrl = 10 kHz`（`Ts = 100 µs`）；PI 由带宽法设定 800 Hz（`Kp = Ls·2π·800 ≈ 1.00531 V/A`、`Ki = Rs·2π·800 ≈ 1256.64 V/(A·s)`，`Kaw` 按 PI 内部默认），圆限幅上限 `V_max = v_util·V_DC/√3 = 0.95·24/√3 ≈ 13.16 V`。
- 相域电压方程（三相星形，中性点 `n`）：
  $$v_{xn} = L_s \frac{di_x}{dt} + R_s i_x + e_x, \qquad e_x \text{ 由 }\text{Clarke 逆变换}(-E\sin\theta_e,\ E\cos\theta_e)\text{ 得到（Park 后 }e_q = \omega_e\psi_f\text{）}$$
  平衡对称反电势下中性点电压 $v_n = \tfrac13(v_a + v_b + v_c)$，保证三相电流和始终满足 KCL（脚本自检最大残差 `<1e-14 A`）。数值积分采用小步长积分（目标子步 `10 µs`），避免 `Ts = 100 µs` 单步 Euler 在 `Ls/Rs = 0.8 ms` 下数值粗糙或跨零点抖振。

### 3.2 正常态与中断态模型规则
- **正常态（`MODE_NORMAL`）**：桥端电压取 SVPWM 的 PWM 周期平均电压（ZOH），并假设同步采样点落在低边有效窗口内，反馈等于真实相电流。
  - **模型边界**：**未模拟正常 SVPWM 载波级的窄脉冲采样丢失与死区换流畸变**；正常态窗口问题由 `T_valid` 解析判据单独讨论。因此仿真中观察到的反馈失真完全归因于**中断拓扑**。
- **HIZ（`MODE_HIZ`）**（对应 `COAST` 或 `OISx=OISxN=0` 的 `BKIN`）：
  - `i_x > 0`：低边体二极管续流，`v_x = −V_F − R_sh·i_x`，分流测量 `i_hat_x = i_x`；
  - `i_x < 0`：上管体二极管向母线回馈，`v_x = V_DC + V_F`，分流测量 `i_hat_x = 0`；
  - 即稳态导通映射 `i_hat_x ≈ max(i_x, 0)`。为消除 `i_x = 0` 处理想二极管符号切换引起的代数抖振，在 `±I_EPS`（`0.02 A`）内对二极管支路电压做线性平滑过渡（物理上对应结电容/寄生残流平滑换流带的等效数值处理）。
- **LS_ON（`MODE_LS_ON`）**：三低边沟道稳定导通，`v_x = −R_leg·i_x`（正阻尼），分流映射 `i_hat_x = i_x`（沟道稳定导通后成立），但绕组受反电势驱动的短路电流上升。

### 3.3 控制器模型（Python `Controller` 镜像 C `FocCtrl_Run`）
- `PiModel` 与 C 端 `Pi_CalcUnsat` / `Pi_ApplyUpdate` / `Pi_PresetForTarget` / `Pi_HoldOutput` 一一对应；电压圆限幅用同一 `Foc_LimitVoltageCircle` 径向投影。
- 策略 C 预研斜坡速率默认 **`100 A/s`**（由给定初值约 0 A 爬到 2 A 约需 20 ms 量级），恢复观察窗设为 **`post_s = 50 ms`**；预热段为 **`60 ms`**（脚本自检预热末段 `iq` 稳态误差 `0.00000 A < 0.1 A`）。
- 转子角度连续旋转中注入中断（不是锁轴）：通过设定初相 `theta_e0 = theta_inj − ωe·warm_s` 使第 16 个分层样本分别落在中断切入电角度 `theta_inj` 均匀分布的 16 个相位点上。
- 短中断窗口内转速 `ωe` 按**恒定近似**（未耦合机械转动惯量 `J`）。正式台架若用低惯量 2804 电机，自由停车转速会下降，必须用编码器 `θe(t)` 实测积分核算 `γ = ∫ωe dt`。

## 4. 指标口径与 CSV 字段说明

主汇总 CSV（`main_topology_strategy_summary.csv`）列说明：

| 列名 | 含义 |
|---|---|
| `cell` | 组合标签，如 `HIZ/A`、`HIZ/D_obs`、`LS_ON/B`（`D_obs` 表示 `obs_use_for_recovery=True`） |
| `n` | 电角度相位分层样本数（默认 16） |
| `T_off_ms` | 中断持续时长（主矩阵默认 2.0 ms） |
| `iq_bias_off_mean` | 中断期 ADC 重构 `iq` 相对真值偏差的样本均值（A） |
| `iq_rms_adc_off_mean` | 中断期 ADC 重构 `iq` 的 RMS 误差均值（A） |
| `iq_rms_obs_off_mean` | 中断期开环观测器 `iq` 的 RMS 误差均值（A） |
| `dI_over_true_mean` / `dI_over_true_ci95` | 恢复后探头真值口径 `iq` 超调均值与 95% CI 半宽（`t_0.975,df=n−1` 乘以标准误） |
| `dI_over_true_min` / `dI_over_true_max` | 16 个相位样本超调的最小/最大值（用于展示切入相位敏感性） |
| `dI_over_adc_mean` / `dI_over_adc_ci95` | 恢复后 ADC 口径超调（恢复后桥恢复正常开关，ADC 又恢复准确，故通常与真值口径接近——这也是为什么单看恢复后 ADC 峰值会掩盖中断期失真，必须配 `iq_rms_adc_off_mean` 等指标） |
| `i_end_off_mean` | 中断刚结束（恢复沿之前）的真值 `iq` 均值（分离 LS_ON 的 ASC 边界电流） |
| `dI_over_above_boundary_mean` | 相对中断结束边界电流的额外恢复超调均值（分离拓扑推流与控制器恢复作用） |
| `t_set_mean_ms` / `t_set_settled_n` | 整定时间均值与落入整定带的样本数（整定带 `max(5%·iq*, 0.1 A)`；某组 16 个样本未全部整定时均值列写 `nan`，具体已整定比例看 `t_set_settled_n`） |
| `dv_jump_mean_V` / `dv_jump_ci95_V` | 恢复首拍控制器 q 轴电压指令跳变均值与 CI（衡量 `v_PI*` 连续性，不代表桥端实际电压跳变） |
| `integ_drift_off_mean` | 中断期间积分器净漂移（恢复预置前测量，区分「预置偏移」与「失控漂移」） |

## 5. 解读时必须记住的边界

1. `HIZ` 下观测器 4 ms 误差上界覆盖率 `0.975` 依赖于所选集总误差参数 `D`（默认 `obs_d_v = obs_q_v = 2.0 V`）；换一组更大的 `D` 覆盖率自然变高，论文里必须交代 `D` 的推导/标定方法并给出敏感性，不能把覆盖率当作与参数无关的定理验证。
2. `LS_ON` 的 `dI_over_true`（相对原给定 `2 A`）约 `8.94 A` 是 **ASC 拓扑本身在中断期把电流推到了约 10.8 A** 的结果，四策略几乎一样；比较策略差异要看 `dI_over_above_boundary_mean`、`dv_jump` 和 `t_set`。
3. 策略 C 的整定时间与其斜坡速率强绑定（`100 A/s` 下 HIZ 约 20.3 ms、LS_ON 50 ms 内 0/16 整定）。论文若报告 C，须附斜坡速率敏感性讨论，不能只挑一个不利斜坡速率就宣称「斜坡法不可用」。
4. 结果 JSON 中 `all_passed` 只代表**数值自检与解析一致性检查通过**（半波 1/2 均值、预热稳态、KCL、D 的 `dv_jump` 小于 A/B 且 <0.05 V），不代表台架物理必然复现相同安培数。

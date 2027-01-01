# P1 理论与实验设计文档（方程、测量不确定度、实验矩阵与证据链）

> 适用题目：《三相 PMSM 驱动系统 PWM 中断期间的电流测量有效性与 FOC 无扰恢复研究》（*Current Measurement Validity and Bumpless FOC Recovery Following PWM Interruption in a Three-Shunt PMSM Drive*）
> 配套代码：`mcu/User/control/pi.c`、`mcu/User/control/foc_ctrl.c`；配套模型：`simulation/scripts/pwm_interruption_sim.py`。
> **诚实声明**：TI 公式与引脚极性依据 **DRV832x 数据手册 SLVSDJ3D（Rev. March 2022）第 42 页 Equation (3)、Figure 8-26 与 Table 6-3** 核对；TIM1 Break/OIS 规则基于 STM32 通用定时器框架，写 G4 代码前须对照 **RM0440** 与 CubeMX 复核具体器件位定义。本文中的电机参数均为**预研假设值**，非实测参数；本文不声称通过任何功能安全认证。

---

## 1. 精确物理模型与极性（所有推导的地基）

### 1.1 CSA 与分流电阻极性（SLVSDJ3D p.42 + Table 6-3）
- 接线：`SPx` 接低边 MOSFET 源极（采样电阻高端），`SNx` 接采样电阻低端（另一端接 `PGND`），`SOx` 为 CSA 模拟输出。
- 双向模式（SPI `VREF_DIV=1b` 默认）：偏置 `V_BIAS = V_REF/2`。定义**自上而下（`SPx→SNx`）的分流电流为 `i_sh,x`**：
  $$V_{SPx} - V_{SNx} = R_{sh}\,i_{sh,x}, \qquad V_{SOx} = \frac{V_{REF}}{2} - G_{CSA} R_{sh} i_{sh,x}$$
  相电流 `i_x` 正方向定义为**桥臂中点 `x → 电机绕组`**。正常 SVPWM 低边导通续流时，电流从 `PGND` 向上经采样电阻流入低边支路（`SNx→SPx`），即 `i_sh,x = −i_x`，所以正常采样窗口内的相电流估计为：
  $$\hat i_x = \frac{V_{SOx} - V_{REF}/2}{G_{CSA} R_{sh}} = -i_{sh,x}$$
  上电闭环绕行前必须实测「核零偏 → 小电流核极性」，确认是负反馈而非正反馈。

### 1.2 状态一：六管 Hi-Z（SPI `COAST`，或 `BKIN` 且 `OISx=OISxN=0` 满足前提）
六只 MOSFET 沟道全关，但电感电流与反电势不消失，走体二极管续流：
- **`i_x > 0`**（桥臂流向电机）：电流路径为 `PGND → R_sh（自下而上 SNx→SPx）→ 低边体二极管 D_Lx → x → 绕组`。分流电流大小等于 `i_x`，故 **`i_hat_x ≈ i_x`**（不反号！），相节点电压 `v_x ≈ −V_F − R_sh·i_x`。
- **`i_x < 0`**（电机流回桥臂）：低边二极管反偏截止，电流改经**上桥臂体二极管 `D_Hx`（阳极在 `x`、阴极在 `V_DC`）**流入直流母线，**绕过本相低边采样电阻**，故 **`i_hat_x ≈ 0`**，相节点电压 `v_x ≈ V_DC + V_F`（向母线回馈能量）。

> **半波削零映射（核心命题 P1）**：
> $$\hat i_x \approx \max(i_x, 0), \qquad \hat i_x - i_x = \min(i_x, 0)$$
> 三相重构电流之和 $\sum \hat i_x \neq 0$，**严禁用 $i_c = -(i_a+i_b)$ 重构第三相**。同时 `i_x<0` 相把能量泵回 `V_DC`，若电源不能吸收回馈电流且母线电容小，母线电压会抬升。

**两个闭式/可检验推论**：
1. 由 $\max(i_x,0)=\tfrac12 i_x + \tfrac12|i_x|$，对平衡三相正弦电流，`1/2|i_x|` 项的基波投影为零（只贡献偶次谐波与共模残余），故当电流仍近似连续正弦时，**一个电周期内平均重构电流矢量为真值的 1/2**：
   $$\overline{\hat i_d} \approx \tfrac12 i_d, \qquad \overline{\hat i_q} \approx \tfrac12 i_q$$
   在 `i_d*=0, i_q*=I_q` 下，若中断覆盖整电周期且电流畸变不严重，q 轴平均反馈误差 $\overline{e_q} \approx +\tfrac12 I_q$，给积分器方向恒定的充电。若电流已衰减到断续/近零，该 1/2 均值关系失效，必须用分段时域模型。
2. **电角度相位依赖**：若中断短于一个电周期 $T_e = 2\pi/\omega_e$（500 rpm、4 对极时 $T_e\approx30\text{ ms}$，2 ms 仅推进约 24° 电角度，4 ms 约 48°），平均误差不能按整周期抵消，恢复冲击取决于切入相角 $\theta_e(t_{inj})$。→ **实验纪律：必须做电角度相位分层或随机相位注入，不能只在一个固定角度触发一次就下结论。**

### 1.3 状态二：三低边沟道导通（`OISx=0, OISxN=1` 稳态导通后）
- 沟道双向导电，相电流全部流经低边支路：`i_sh,x = −i_x` → **`i_hat_x = i_x`（映射本身不失效）**。正常 SVPWM 下的采样失效来自高边导通期电流绕过低边、以及换流/死区/窄脉冲使低边有效窗口不足：
  $$T_{valid,x} = T_{L,on,x} - T_{dead,x} - T_{blank,x} - T_{CSA,set,x} - T_{ADC,margin}$$
  判据：`T_valid,x ≥ T_ADC,required`（含采样保持与建立时间）。DRV832x 在 `CSA_GAIN = 5/10/20/40 V/V` 时稳定到 1% 的典型 `t_SET` 约 **150/300/600/1200 ns**（SLVSDJ3D 电气特性表）。
- **正阻尼状态方程**：设 `R_leg = R_DS(on) + R_sh`，节点向下电流为 `−i_x`，故节点对 `PGND` 电压 `v_x = −R_leg·i_x`（`v_n = 0`）：
  $$\frac{di_x}{dt} = -\frac{(R_s + R_{leg})\,i_x + e_x}{L_s}$$
  电阻项阻尼系数 `−(R_s+R_leg)/L_s < 0` 为**正阻尼**（能量耗散）。若误写成 `v_x = +R_leg·i_x` 会得到 `(R_leg − R_s)/L_s`，当 `R_s=0.25 Ω > R_leg≈0.012 Ω` 时出现**负阻尼发散**，属建模符号错误。
- 物理实质：三低边同时导通即 **ASC（Active Short Circuit）主动短路制动**，反电势驱动短路电流，须遵守低速、低压、限流、短窗口红线。

### 1.4 `BKIN` 不天然等于 `COAST`：5 个前提
TIM1 Break 清 `MOE` 后要落到目标桥臂状态，须同时满足：
1. `CHx→INHx`、`CHxN→INLx` 接线对应正确，且 `CCxP/CCxNP` 极性为预期方向；
2. DRV8323 经 SPI 配成 **6x 独立 PWM 模式**（3x/1x 下 `INLx` 含义不同或被内部逻辑接管）；
3. `OSSI`（Idle 模式空闲选择）、`CCxE/CCxNE`、死区逻辑与 GPIO 复用使 `MOE=0` 后引脚处于预期电平；
4. 驱动器未被 `ENABLE` 拉低进睡眠（`ENABLE` 低电平 ≥1 ms 进 `tSLEEP`；`tRST` 复位脉冲为 8–40 µs）、`nFAULT` 锁存或内部保护改写栅极输出；
5. 上功率前先用静态测试程序 + 弱电 DL16/示波器实测并固化 `OISx=OISxN=0` 与 `OISxN=1` 两组真值表。

---

## 2. 三类误差严格分开

$$\boxed{\text{电流拓扑映射错误} \;\neq\; \text{模拟链路测量误差} \;\neq\; \text{采样时序/保持误差}}$$

| 类别 | 物理来源 | 典型量级/特征 |
|---|---|---|
| 1. 拓扑映射错误 | 采样回路拓扑改变（如 COAST 负半周电流绕开分流电阻） | 与相电流同阶（可达 1–2 A 甚至更大），12-bit ADC 量化完全解释不了 |
| 2. 模拟链路误差 | CSA 增益误差（5 V/V 档规格约 ±3% 内）、失调与温漂、CMRR、带宽限制（`t_SET`）、输出摆幅饱和 | 百分比级或 mV 失调级，需标定与不确定度预算描述 |
| 3. 采样时序误差 | 触发点不在 `T_valid` 内、转换/计算延迟、触发抖动 `u(t_s)` 乘 `|di/dt|` | 恢复瞬态 `|di/dt|` 远大于稳态，**同一抖动下恢复瞬态误差显著放大** |

---

## 3. 三个理论硬模块

### 3.1 模块一（最高优先级）：含电压矢量限幅的 Bumpless Transfer 积分器预置

本实现 PI 为纯 PI 电压（`v_ff = 0`，未加解耦前馈）：
$$u_d = K_{pd} e_d + I_d, \qquad u_q = K_{pq} e_q + I_q, \qquad e_d = i_d^* - i_d,\quad e_q = i_q^* - i_q$$
若日后加前馈 `v_ff`（表贴式 `v_d*=u_d−ωe·L_q·i_q`、`v_q*=u_q+ωe·(L_d·i_d+ψf)`），前馈电流取值必须全篇统一写明（建议用恢复目标电流或中断前滤波值并做敏感性说明，避免用失真的 `i_hat_q` 再制造一次前馈跳变）。

恢复瞬间希望 PI 输出衔接目标电压 `v_target = [v_d,target, v_q,target]^T`，无扰条件 `v_dq*+ = v_target` 给出解析预置：
$$I_d^{pre} = v_{d,target} - K_{pd} e_d^+ - v_{ff,d}^+, \qquad I_q^{pre} = v_{q,target} - K_{pq} e_q^+ - v_{ff,q}^+$$

**线性 SVPWM 圆限幅约束与径向投影**：代码使用 `V_max = v_util · V_DC/√3`（`v_util = 0.95`），圆半径上限：
$$\|\mathbf v_{target,sat}\| \le V_{max}, \qquad \mathbf v_{target,sat} = \min\!\left(1, \frac{V_{max}}{\|\mathbf v_{target}\|}\right)\mathbf v_{target}, \qquad \mathbf I^{pre} = \mathbf v_{target,sat} - K_p \mathbf e^+ - \mathbf v_{ff}^+$$
- `v_target` 选择规则（代码固定）：取**中断前最后一个正常态圆限幅后有效电压矢量** `(vd_hold_v, vq_hold_v)`，恢复时再经一次当前 `V_max` 圆投影（防止中断期间母线电压跌落导致 `v_target` 超出新上限）。
- 预置后积分器本身还要做 `±out_limit` 夹紧（`Pi_PresetForTarget` 内实现），保证单轴与圆约束不自相矛盾。
- 代码顺序纪律：预置完成后**在同一拍紧接着执行正常 PI 计算与单次精确抗饱和回代**，保证恢复首拍输出恰好等于圆投影后的 `v_target,sat`（若目标在圆内即等于 `v_target`）。

**单次精确抗饱和（日常与中断期统一）**：
1. `u_unsat = Pi_CalcUnsat(ref, fb)`（只算 `Kp·e + integ`，不动积分器）；
2. `Foc_LimitVoltageCircle` 对 `(u_unsat_d, u_unsat_q)` 做圆限幅得最终 `(v_d, v_q)`（即 `u_applied`）；
3. `Pi_ApplyUpdate(pi, u_unsat, u_applied)`：执行一次 `integ += dt·(Ki·e + Kaw·(u_applied − u_unsat))`（夹在 `±out_limit`），输出 `u_applied`。

**必须诚实声明的物理边界**：D 保证的是 **MCU 计算的 PI 电压指令 `v_PI*` 在恢复瞬间连续**，**不保证电机端实际电压 `v_bridge` 连续**（中断期端电压由体二极管/续流回路决定，恢复后由 SVPWM 决定）。论文与实验须分开记录/估算 `v_bridge⁻`、`v_PI+` 与 `v_bridge+`。

**四种策略公平对照（正式固定 A/B/C/D，D 为主方案）**：

| 策略 | 代码枚举 | 定义 |
|---|---|---|
| A | `FOC_REC_A_CONTINUOUS` | 中断期 PI 照常积分（暴露失真反馈 windup 基线） |
| B | `FOC_REC_B_FREEZE` | 中断期冻结积分器（`Pi_HoldOutput`），恢复后照常积分 |
| C | `FOC_REC_C_REF_RAMP` | 中断期冻结积分器 + 恢复后送入 PI 的 q 轴参考 `iq_ref` 从中断恢复时刻的 ADC 重构反馈电流值（夹在 `±i_limit`）起按设定斜率 `ramp_rate_a_per_s` 爬向目标 `iq*`，恢复后 PI 以该斜坡参考正常闭环积分（`Pi_ApplyUpdate`），详见 `foc_ctrl.c` |
| D | `FOC_REC_D_BUMPLESS` | 中断期冻结 + 恢复沿解析积分器预置（含圆投影）后同拍正常 PI 计算 |

**评价指标（同时报探头真值口径与 ADC 口径）**：
$$I_{peak} = \max_t \sqrt{i_d^2+i_q^2}, \qquad \Delta I_{overshoot} = I_{peak} - I_{reference}, \qquad V_{dq,peak} = \max_t\sqrt{v_d^2+v_q^2}$$
$$T_{settling} = \min\{t : |i_q(\tau) - i_q^*| < \epsilon\ \forall \tau \ge t\} \quad (\epsilon \text{ 预先规定，如 }5\%\,I_{ref}\text{ 或 }0.1\text{ A})$$
同时记录 `dv_jump = |v_PI*(t_rec+) − v_PI*(t_rec−)|` 与中断结束边界电流 `i(t_rec)`（用于把 LS_ON 的 ASC 制动电流与恢复超调分开）。

### 3.2 模块二：拓扑感知开环电流观测器（默认只监测、不默认接管）

dq 轴 PMSM 电流方程（表贴式 `L_d = L_q = L_s`）：
$$\frac{di_d}{dt} = \frac{v_d - R_s i_d + \omega_e L_q i_q}{L_d}, \qquad \frac{di_q}{dt} = \frac{v_q - R_s i_q - \omega_e(L_d i_d + \psi_f)}{L_q}$$

- **输入电压纪律**：COAST/BKIN 中断期间**严禁把最后一次命令 `v_dq*` 当实际桥端电压**。代码按相观测电流符号计算相桥端电压（HIZ：`v_x = −V_F`（`i_x>0`）或 `V_DC+V_F`（`i_x<0`）；LS_ON：`v_x = −R_leg·i_x`），再经 Clarke/Park（角度用编码器实时 `θe`）得 `v_d, v_q`。
  - 定位说明：这里**角度来自编码器、电流反馈来自模型**（不是完全无传感器的转子位置未知观测器），论文 Scope 必须写明。
  - 实现细节（代码与模型一致）：因 `Ls=0.2 mH`、`Ts=100 µs` 时 `Ts/Ls = 0.5`，单步 Euler 跨零点换流时易抖振，代码在每个控制周期内做 **10 个 `dt_sub = Ts/10`（10 µs）子步**，子步中点角 `θe + ωe·dt_sub·(k+0.5)` 统一做 Park 变换并切换二极管支路电压。
  - 正常态时观测器锚定有效测量值（`obs_id = id_meas, obs_iq = iq_meas`，计时清零）；中断态自由积分并累积 `obs_elapsed_s`。
- **简化误差上界**：把交叉耦合/参数/角度误差集总为幅值界 `D_d, D_q`（代码取 `D = max(D_d, D_q)` 输出标量上界 `obs_bound_a`）：
  $$|e(t)| \le |e_0| e^{-\frac{R_s}{L_s}t} + \frac{D}{R_s}\left(1 - e^{-\frac{R_s}{L_s}t}\right)$$
  `D_q` 在正式论文推导中应把电角度误差、`ψf` 误差、`Ls` 误差引起的交叉耦合项分项写全（或矩阵范数推导）。`obs_use_for_recovery=1` 时允许策略 D 用观测器 `i_hat` 计算恢复沿 `e+`（仅作对照实验，默认 0 用 ADC）。
- **验证判据**：恢复瞬间比对 `i_hat(t_rec)` 与电流探头真值，检验实测误差落在所选 `D` 对应上界内的覆盖率；只有误差上界本身小于预设阈值时才讨论用观测器提供恢复初值。预研模型已提示：短中断下低边 ADC 的 RMS 误差可能小于开环观测器，因此观测器的价值首先是**给出独立模型轨迹与误差包络**，而不是无条件替代传感器。

### 3.3 模块三：测量不确定度预算与差异显著性检验（GUM + 统计离散度分开报）

回答评审必杀问：「你说 D 比 B 超调低 0.15 A，你的探头误差是不是也有这么大？」

1. **CSA/ADC 电流测量模型与灵敏度系数**：$i = \dfrac{A}{G_{CSA} R_{sh}}$，$A = V_{REF}/2 - V_{SO}$。
   $$\frac{\partial i}{\partial V_{SO}}=-\frac{1}{G_{CSA}R_{sh}},\quad \frac{\partial i}{\partial V_{REF}}=\frac{1}{2G_{CSA}R_{sh}},\quad \frac{\partial i}{\partial G_{CSA}}=-\frac{A}{G_{CSA}^2 R_{sh}},\quad \frac{\partial i}{\partial R_{sh}}=-\frac{A}{G_{CSA}R_{sh}^2}$$
   各分量近似独立时：
   $$u_c^2(i) = \sum_{k \in \{V_{SO}, V_{REF}, G_{CSA}, R_{sh}\}} \left(\frac{\partial i}{\partial k}\right)^2 u^2(k)$$
2. **ADC 量化、INL 与触发抖动**（`N` 位 ADC，`LSB = V_ADCREF/2^N`）：
   $$u_{quant} = \frac{LSB}{\sqrt{12}}, \qquad u_{INL} = \frac{INL_{max}\cdot LSB}{\sqrt{3}}, \qquad u_{jitter}(i) = \left|\frac{di}{dt}\right| u(t_s)$$
   另计 ADC 参考电压不确定度 `u(VREF_ADC)`。
3. **电流探头与示波器基准**：探头绝对限差若为 $\Delta I_{probe} = a\%|I| + b\%\,I_{range}$，矩形分布标准不确定度 $u_{probe,acc} = \Delta I_{probe}/\sqrt{3}$；另列零漂、噪声 RMS、示波器垂直增益误差。带宽影响不硬折成静态百分比，用恢复上升时间与探头/示波器带宽评估幅值衰减与相位延迟边界。
4. **合成、扩展不确定度与显著性判据**：
   $$u_c = \sqrt{\sum_j u_j^2}, \qquad U = k\,u_c\ (k \approx 2,\ \text{约 }95\%\text{ 覆盖水平})$$
   两策略独立重复测量峰值均值差 `ΔI = I_peak,B − I_peak,D`（若共用同一仪器基准须考虑协方差项 $u^2(\Delta I)=u_B^2+u_D^2-2\,\mathrm{Cov}(B,D)$）：
   - 参考线：`|ΔI| > 2·u(ΔI)` 作为差异超出仪器测量不确定度的工程判据；
   - **正式论文同时报告**：每组 `n ≥ 10` 次重复实验均值的样本标准差、基于 t 分布（或 bootstrap）的 **95% 置信区间**与效应量。
   - **概念分层写清**：仪器规格/GUM 不确定度与样本统计离散度（随机相位、非平稳噪声）是两回事，**不混为一谈**；实验设计时固定相位扇区重复测（降低相位方差）或均匀分层抽样（估计相位引起的方法内方差）需在方法章交代。
5. **信噪比预筛门槛**（自定义工程目标，非行业标准）：实测稳态 ADC 等效电流噪声标准差 `σ_ADC` 与探头噪声 `σ_probe`，定义 `SNR_current = |Δi| / sqrt(σ_ADC² + σ_probe²)`，目标 **`SNR_current > 5`**；达不到的短 `T_off` 档位先做 SNR 标定再决定是否纳入恢复主矩阵。

### 3.4 无量纲参数（跨工况可解释性）
$$\lambda = \frac{R_s T_{off}}{L_s} \quad (\text{中断时长与定子电气时间常数之比}), \qquad \gamma = \omega_e T_{off} \quad (\text{中断期间推进的电角度，rad})$$
若自由停车使小惯量电机转速明显下降，必须用编码器实测 `θ_e(t)` 积分核算实际 `γ`，不能全程拿恒定 `ωe` 近似。

---

## 4. 实验激励边界与时间尺度

### 4.1 SP 注入方法边界（红线）

| 实验内容 | 允许 `SPx` 电压注入？ | 接闭环 FOC？ | 说明 |
|---|---|---|---|
| `OCP_MODE`/`CBC`/`TRETRY`/`SEN_LVL` 状态机、`nFAULT` 时序表征 | 允许（限流保护下） | **否** | 只回答驱动器保护路径如何动作；核实 CBC 位「PWM input 清除」与 `tRETRY` 自动恢复在 20 kHz 连续 PWM 下的真实先后关系 |
| `nFAULT → BKIN` 硬件 Break 时序、`OIS` 引脚状态真值表 | 信号级测试信号即可（甚至测试 GPIO/开关拉低 BKIN） | 先弱电后低压 | 弱电阶段不接功率桥用 DL16/示波器验证定时器硬件通路 |
| 低边电流采样可信度（P1 命题） | **禁止** | **是** | 主对照用 `COAST`（SPI `0x02` 的 `COAST` 位，6x 下可用）与 `BKIN`（`AOE=0`） |
| 恢复策略 A/B/C/D 对照（P3 命题） | **禁止** | **是** | 同上。原因：`SEN_OCP` 与 CSA 共用 `SPx`，注入电压同时改变 `V_SPx−V_SNx`，人为制造 ADC 假电流，无法区分「关桥效应」与「注入污染」 |

### 4.2 两个时间尺度（20 kHz 下 `T_s = 50 µs`）
- **`TRETRY = 50 µs` 档 / 高频 CBC**：等于 1 个 PWM 周期（注意 DRV832x SPI 版 `TRETRY` 只有 **4 ms 或 50 µs** 两档）。用于研究逐周期 PWM 截断、开关窗口错位与单周期采样可信度，**不承担主要积分器 windup/大超调研究**。
- **`TRETRY = 4 ms` / 受控中断（200 µs–4 ms）**：用于观察可分辨的电流衰减、PI 状态偏移与恢复瞬态，并做 `T_off` 扫描曲线。50 µs 下即使反馈被读成恒 0，2 A 误差、典型积分增益下积分偏移也只有 ~0.05 V 量级（模型相关），不要拿 50 µs 去硬证大 windup，也不要拿 4 ms 去代表逐周期保护。

---

## 5. 两阶段实验矩阵与自动化采集

### 5.1 阶段 I：驱动器保护参数与状态机表征（允许开环 SP 注入，预算约 6 h）
- 固定 **4 组寄存器组合**：`CBC ∈ {0, 1}` × `TRETRY ∈ {50 µs, 4 ms}`，先回读校验寄存器写入生效。
- 受控 `SP` 注入触发 `SEN_OCP`，同步抓 `nFAULT`、栅极输出（低压测试点或合格差分探头）、故障状态寄存器与恢复波形。
- **必须回答的事实问题**：① `CBC=1` 时改变 `TRETRY` 是否无效（若行为相同，作为「参数无效性」对照如实报告，不硬编差异）；② 20 kHz 连续 PWM 下「PWM input 清故障」与 `tRETRY` 定时重试哪个先起作用、实际恢复周期是多少；③ `Report Only` 模式下 `nFAULT` 低电平持续时间混入 `CLR_FLT` 软件延迟，不单独拿它当过流能量（I²t）判据。
- 阶段 I 的输出用于**选定阶段 II 的代表性中断时长档位**，不要求把 CBC/retry 全塞进闭环矩阵。

### 5.2 阶段 II：闭环 FOC 恢复主实验与机理扩展包
1. **主矩阵 `M_main`（出论文主结果表与统计图）**：
   - 中断方式（2 水平）：`COAST`（SPI `COAST` 位触发 Hi-Z）vs `BKIN`（`nFAULT` 或测试信号触发，固定 `AOE=0, OISx=OISxN=0` 使两者同为六管 Hi-Z 拓扑，分离「触发源差异」与「续流拓扑差异」）；
   - 恢复策略（4 水平）：A / B / C / D；
   - 运行点（2 水平）：低速轻载（如 500 rpm 或安全低速带惯量盘）vs 中速中载；
   - 合计 `2 × 4 × 2 = 16` 组主工况；每组在固定 `T_off`（由阶段 I 与仿真预筛选出的代表性可观测档）下采集 **`n ≥ 10` 次有效独立重复**。
2. **中断时长扫描 `M_sweep`（冲 75+ 关键证据图）**：对 A、B、D（至少 B 与 D）在 1–2 个固定运行点扫 4 档 `T_off`（例如 200 µs / 1 ms / 2 ms / 4 ms，或按 SNR>5 预筛调整），画「超调 / 整定时间 / 积分器偏移随 `λ, γ` 变化的模型预测带 vs 实测均值 ± 95% CI 散点」。
3. **物理机理与鲁棒性扩展包 `M_ext`（样本量按需，不强求每组 16 次）**：
   - **`OISx` 续流路径对照**：低速低能下对比 `BKIN (OISxN=0)`（Hi-Z → 半波削零）与 `BKIN (OISxN=1)`（三低边导通 → 映射不失效但经受控制动衰减），直接验证命题 P1；
   - **电角度相位分层/随机相位注入**：把切入电角度 `θe` 分为 ≥4 个相位扇区（或均匀随机抽样），检验切入相位对恢复冲击的影响；
   - **`AOE=1` 低能量对照**：验证硬件自动恢复 `MOE` 与控制器积分器/参考未准备好之间的失配瞬态（短窗口、低压、限流）；
   - **真实 `SEN_OCP` / `nFAULT` 触发验证（条件触发项）**：仅当台架能稳定、安全重复触发时，选 1–2 个核心策略（如 B 与 D）复测作为外部有效性验证；触发不稳定则如实写进 **Threats to Validity**，绝不硬凑数据。

### 5.3 自动化连续触发与数据双记录（替代低效「每次停机重稳 3 分钟」）
- **同运行点连续触发**：PC Python 串口脚本向 G4 下发「在第 k 个指定电角度相位（或随机相位）触发一次 `T_off` 中断，间隔 1–2 s 充分恢复」序列，同一运行点稳定后连续采集 **n ≥ 10** 次有效重复。
- **双通道记录**：
  1. 示波器侧：分段存储（Segmented Memory，若机型支持）或模板单次触发自动存 CSV/截图（电流探头相电流真值 + 必要节点电压）；
  2. G4 片内侧：**TIM1/DMA 环形缓冲**记录触发前后窗口的三相 ADC 原始值、`I_d/I_q` 积分器状态、`θe`、`bridge_mode`/中断标志与恢复标志；试验间隙批量经 UART 上传 PC，帧带序号与 CRC。
- **预注册剔除规则**：实验前写死剔除条件（如触发前未满足稳态判据、通信 CRC 错帧、驱动器意外锁存故障），**剔除须记录次数与原因，严禁按「结果不好看」挑数据**。
- 仓库已有可复用基础：`srv_cmd`/`srv_telem`（低速参数与监控）与上位机 `host/`（波形显示）；中断连发控制与 DMA 高速缓冲上传脚本将在 S1 寒假 Track 2 与 G4 到位后开发。

### 5.4 保底最小可行包（不依赖真实 `SEN_OCP` 触发）
若 Gate 1/2 触发降级或真实 OCP 始终触发不稳，以下 7 项仍构成完整保底实验链（与三个理论模块一起构成目标 74–76 的最小可行包）：
1. G4 正常 FOC 电流环基线（20 kHz 或已标定频率，`dq` 稳定）；
2. `BKIN` 硬件关断表征（弱电可控信号即可测时序）；
3. `COAST` 六管 Hi-Z 与 `BKIN (OISxN=0/1)` 续流路径对照；
4. ADC 电流重构值 vs 独立电流探头真值误差量化（检验半波削零/窗口失效模型）；
5. 拓扑感知电流观测器预测值 vs 探头真值（含误差上界检验）；
6. 策略 A/B/C/D 恢复对照（COAST 与 BKIN 下均可完成）；
7. 测量不确定度预算 + 显著性检验（理论预测曲线 vs 实测置信区间）。

---

## 6. 已核实的文献、手册与引用纪律

> 以下文献题名/DOI 已经 Crossref 等渠道核实存在，但**正式写论文引用前须下载原文核对卷期页码、作者顺序与具体结论**，不凭摘要或记忆写页码。

1. **Zhu et al. (2022)**. *Phase Current Reconstruction Error Suppression Method for Single DC-Link Shunt PMSM Drives at Low-Speed Region*. **IEEE Transactions on Power Electronics**, 2022. DOI：**`10.1109/TPEL.2021.3136610`**。
   - 定位：低速区单母线分流重构误差抑制，属采样窗口/重构误差相邻 prior art。本文与其差异：研究**三低边 CSA 在功率桥退出正常 SVPWM 后的中断拓扑**下的映射变化与恢复控制，不比正常窄脉冲重构算法。
2. **Olson 等（ASC 相关）**：DOI **`10.1109/ACCESS.2024.3440015`**（ASC 有界转矩/退磁方向）；DOI **`10.1109/TTE.2024.3387077`**（不连续 ASC 相关）。
   - 用途：支撑 `OISxN=1` 三低边导通即三相主动短路（ASC）的物理性质与低速低能安全约束（本文不做容错 ASC 控制研究）。
3. **参考手册与数据手册（写码与接线准绳）**：
   - TI **`DRV832x` 数据手册 SLVSDJ3D**（Rev. March 2022）：CSA 见 §8.3.4、Eq. (3)（p.42）、Table 6-3、`VREF_DIV`、`CSA_GAIN` 5/10/20/40 V/V 与 `t_SET`；保护与控制寄存器 `CBC`（`0x04` bit10，默认 1）、`OCP_MODE`（`0x05`）、`TRETRY`（4 ms / 50 µs）、`OCP_DEG`（2/4/6/8 µs，**是过流去毛刺时间，不是 PWM 输入滤波时间**）、`SEN_LVL`、`SEN_OCP`；控制位 `COAST`（`0x02`，6x 可用）与 `BRAKE`（仅 1x）区别；`CLR_FLT`、`tRST`（8–40 µs）、`tSLEEP`（≥1 ms）与 `tWAKE`（≈1 ms）。
   - TI **BOOSTXL-DRV8323RS 用户指南 SLVUB01C**：核对跳线帽、BoosterPack 引脚、采样电阻与功率地拓扑的唯一准绳（接硬件前重新下载核对版本）。
   - ST **RM0440**（STM32G4 参考手册）与 **STM32G474RE** 数据手册：TIM1 Break/`MOE`/`OIS`/`OSSI`/`AOE`、BKIN 极性与滤波位、ADC 外部触发源 `EXTSEL` 映射（具体编码必须查 RM 表与 CubeMX，不猜值）。
   - ST **MCSDK** / TI **InstaSPIN** 官方文档：用于准确陈述已有低边采样窗口与电流重构能力边界，避免把成熟工程功能写成本文原创。

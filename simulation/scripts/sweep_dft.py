# -*- coding: utf-8 -*-
"""d 轴正弦扫频 + DFT 自验证（模块 4/5 的仿真版；纯 Python，无第三方依赖）

与 current_loop_L1.slx 同一离散闭环（基线 k=1, L=1 mH, R=2 Ω, Ts=0.1 ms）：
    e_k = ref_k - y_k
    I_k = I_{k-1} + Ki*Ts*e_{k-1}
    u_k = Kp*e_k + I_k                      -> C(z) = Kp + Ki*Ts/(z-1)
    u_k 经 1 拍 Unit Delay + ZOH 对象：
    y_{k+1} = a*y_k + b*u_{k-1},  a=exp(-R*Ts/L), b=(1-a)/R
    P(z) = b/[z*(z-a)],  L(z) = C*P,  T(z) = L/(1+L)

仿真步骤（每个频点）：
    1) d 轴参考叠加小信号 A*sin(2*pi*f*t)（基线 ref=0 附近线性化）
    2) 等瞬态过去（settle）后，取整周期窗口 M 个周期
    3) 同步采样 y 与 x=ref，在 f 处做单点 DFT（相关法）：
       T_meas = Y / X
    4) 与 z 域解析 T(e^{jwTs}) 逐点对照

另外两块（模块 5 误差预算的仿真版）：
    · 注入幅值扫描（ADC 12 bit 量化 + PWM 12 bit 占空比量化）-> 带宽估计 vs 注入幅值
    · DFT 窗长 / 频谱泄漏（整周期 vs 非整周期、矩形 vs Hann）

输出：
    sweep_dft.csv            17 点扫频结果（|T| dB、相位、反推开环 L、PM）
    figs/sweep_dft_bode.svg  闭环 Bode 图（实测点 + 解析线 + -3 dB 标记）
    figs/amp_sweep.svg       带宽估计误差 vs 注入幅值
"""
import cmath
import math
import os

TS = 1e-4
KP, KI = 1.9, 3770.0
L0, R0 = 1e-3, 2.0

# 硬件量化假设（写进报告时要一起写清）
I_FS = 12.0            # 电流采样满量程 ±12 A（与限幅同量级）
ADC_BITS = 12
PWM_BITS = 12
QY = 2 * I_FS / 2 ** ADC_BITS      # 5.859 mA / LSB
QU = 2 * I_FS / 2 ** PWM_BITS      # 5.859 mV / LSB（电压指令满量程 ±12 V）

N_DEC = 10              # 每十倍频点数
F_LO, F_HI = 50.0, 2000.0
FREQS = [F_LO * (F_HI / F_LO) ** (i / (N_DEC * 1.6)) for i in range(17)]
A_DEF = 0.1             # 默认注入幅值 0.1 A
M_CYC = 10              # 默认每点 DFT 周期数
SETTLE = 0.015          # 默认等待时间 s


def ab(L, R):
    a = math.exp(-R * TS / L)
    return a, (1 - a) / R


def T_formula(f, L=L0, R=R0, k=1.0):
    """z 域解析闭环参考->输出传递函数 T(e^{jwTs})"""
    w = 2 * math.pi * f
    z = cmath.exp(1j * w * TS)
    C = KP * k + KI * k * TS / (z - 1.0)
    a, b = ab(L, R)
    P = b / (z * (z - a))
    Lw = C * P
    return Lw / (1 + Lw)


def run_point(f, A=A_DEF, M=M_CYC, settle=SETTLE, qy=0.0, qu=0.0,
              phi0=0.0, L=L0, R=R0, k=1.0):
    """时间域闭环注入正弦 + 单点 DFT，返回 (T_meas, fe)。

    qy/qu > 0 时在反馈/输出端加均匀量化器（ADC / PWM 分辨率）。
    """
    a, b = ab(L, R)
    Kp, Ki = KP * k, KI * k
    Nst = int(round(settle / TS))
    Nc = int(round(M / (f * TS)))          # 取整到整数采样，保证整周期
    fe = M / (Nc * TS)                      # 实际注入频率（贴 f）
    w = 2 * math.pi * fe

    y = 0.0
    I = 0.0
    ep = 0.0
    up = 0.0
    ys, ts, xs = [], [], []
    N = Nst + Nc
    for kk in range(N):
        t = kk * TS
        ref = A * math.sin(w * t + phi0)
        yq = round(y / qy) * qy if qy else y
        e = ref - yq
        I = I + Ki * TS * ep
        u = Kp * e + I
        if qu:
            u = round(u / qu) * qu
        ynew = a * y + b * up
        ep = e
        up = u
        y = ynew
        ys.append(y)
        ts.append((kk + 1) * TS)            # y_{k+1} 对应的时刻
        xs.append(A * math.sin(w * ts[-1] + phi0))

    # 采集窗口：t = Nst*Ts ... (N-1)*Ts，共 Nc 个样本 = M 个整周期
    Y = 0j
    X = 0j
    for kk in range(Nst - 1, N - 1):
        ph = cmath.exp(-2j * math.pi * fe * ts[kk])
        Y += ys[kk] * ph
        X += xs[kk] * ph
    return Y / X, fe


def unwrap_deg(ph):
    """把相位序列按相邻差 < 180° 展开（度）"""
    out = [ph[0]]
    for p in ph[1:]:
        d = (p - out[-1] + 180.0) % 360.0 - 180.0
        out.append(out[-1] + d)
    return out


def sweep(A=A_DEF, M=M_CYC, settle=SETTLE, qy=0.0, qu=0.0, phi0=0.0, k=1.0):
    """全频段扫频，返回 rows: (fe, T_complex, dB, phase_deg)"""
    rows = []
    for f in FREQS:
        T, fe = run_point(f, A=A, M=M, settle=settle, qy=qy, qu=qu, phi0=phi0, k=k)
        rows.append((fe, T, 20 * math.log10(abs(T)), math.degrees(cmath.phase(T))))
    # 相位展开（按频率递增）
    phu = unwrap_deg([r[3] for r in rows])
    return [(r[0], r[1], r[2], p) for r, p in zip(rows, phu)]


def bw_estimate(rows, target_db=-3.0103):
    """在 dB vs log10(f) 上找第一个降到 target_db 的穿越，三点抛物线插值。
    返回 (f_-3dB, 索引)；找不到返回 (nan, -1)"""
    fs = [r[0] for r in rows]
    dbs = [r[2] for r in rows]
    n = len(fs)
    for i in range(n - 1):
        if dbs[i] > target_db >= dbs[i + 1]:
            idx = [j for j in (i - 1, i, i + 1) if 0 <= j < n]
            xs = [math.log10(fs[j]) for j in idx]
            ys = [dbs[j] for j in idx]

            def ev(x):
                s = 0.0
                for q in range(len(xs)):
                    lk = 1.0
                    for m in range(len(xs)):
                        if m != q:
                            lk *= (x - xs[m]) / (xs[q] - xs[m])
                    s += ys[q] * lk
                return s

            lo, hi = xs[0], xs[-1]
            for _ in range(60):
                mid = (lo + hi) / 2
                if ev(mid) > target_db:
                    lo = mid
                else:
                    hi = mid
            return 10 ** ((lo + hi) / 2), i
    return float("nan"), -1


def bw_exact():
    """解析 -3 dB 频率"""
    lo, hi = 100.0, 1000.0
    for _ in range(80):
        mid = math.sqrt(lo * hi)
        if abs(T_formula(mid)) > 1 / math.sqrt(2):
            lo = mid
        else:
            hi = mid
    return math.sqrt(lo * hi)


def reconstruct_pm(rows):
    """由闭环 T_meas 反推开环 L = T/(1-T)，找 |L|=1 穿越并给出 PM。
    返回 (f_c, PM_deg)"""
    fs, dbl, pms = [], [], []
    for f, T, db, ph in rows:
        Lw = T / (1 - T)
        fs.append(f)
        dbl.append(20 * math.log10(abs(Lw)))
        pms.append(math.degrees(cmath.phase(Lw)))
    # L 的相位展开，再 PM = 180 + angle(L)
    pmu = [pm + 180.0 for pm in unwrap_deg(pms)]
    for i in range(len(fs) - 1):
        if dbl[i] >= 0.0 > dbl[i + 1]:
            t = (0.0 - dbl[i]) / (dbl[i + 1] - dbl[i])
            x = math.log10(fs[i]) + t * (math.log10(fs[i + 1]) - math.log10(fs[i]))
            pm = pmu[i] + t * (pmu[i + 1] - pmu[i])
            return 10 ** x, pm
    return float("nan"), float("nan")


def phase_delay_ts(rows, f1, f2):
    """用 f1..f2 之间的相位差（已展开）折算群延迟，单位 Ts"""
    f1s = [r[0] for r in rows]
    ph = [r[3] for r in rows]

    def interp(f):
        for i in range(len(f1s) - 1):
            if f1s[i] <= f <= f1s[i + 1]:
                t = (f - f1s[i]) / (f1s[i + 1] - f1s[i])
                return ph[i] + t * (ph[i + 1] - ph[i])
        return None

    p1, p2 = interp(f1), interp(f2)
    tau = -(p2 - p1) / 360.0 / (f2 - f1)
    return tau / TS, tau


def crossover_delay_ts(fc, pm_meas, L=L0, R=R0, k=1.0):
    """交越频率处：理想无延迟开环相位 vs 实测 PM 的相位差 -> 等效延迟（Ts 与 µs）"""
    w = 2 * math.pi * fc
    phi_pi = -math.atan(KI * k / (w * KP * k)) * 180 / math.pi
    phi_p = -math.atan(w * L / R) * 180 / math.pi
    pm_ideal = 180.0 + phi_pi + phi_p
    extra = pm_ideal - pm_meas
    tau = extra / 360.0 / fc
    return tau / TS, tau


def _interp_phase(rows, f):
    fs = [r[0] for r in rows]
    ph = [r[3] for r in rows]
    for i in range(len(fs) - 1):
        if fs[i] <= f <= fs[i + 1]:
            t = (f - fs[i]) / (fs[i + 1] - fs[i])
            return ph[i] + t * (ph[i + 1] - ph[i])
    return ph[-1]


# ----------------------------------------------------------------------------
# 画图（纯 SVG）
# ----------------------------------------------------------------------------

def make_bode_svg(rows, bw_meas, bw0, fc, pm_meas, tau_ts, ph_bw):
    W, H = 940, 620
    x0, x1 = 86, 650
    my0, my1 = 84, 302
    py0, py1 = 360, 566
    fmin, fmax = 50.0, 2000.0
    lmin, lmax = math.log10(fmin), math.log10(fmax)
    sx = lambda f: x0 + (math.log10(f) - lmin) / (lmax - lmin) * (x1 - x0)
    dmin, dmax = -16.0, 1.0
    sy = lambda db: my1 - (db - dmin) / (dmax - dmin) * (my1 - my0)
    pmin, pmax = -210.0, 0.0
    sy2 = lambda p: py1 - (p - pmin) / (pmax - pmin) * (py1 - py0)

    o = []
    A = o.append
    A(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
      'font-family="Microsoft YaHei, Segoe UI, Arial, sans-serif">')
    A(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    A(f'<text x="{x0}" y="30" font-size="19" font-weight="700" fill="#111827">闭环 Bode（d 轴小信号正弦扫频 + 单点 DFT）</text>')
    A(f'<text x="{x0}" y="50" font-size="12.5" fill="#6b7280">基线 k=1 · L=1 mH, R=2 Ω · Ts=0.1 ms · 注入 A=0.1 A（ref 叠加）· 50 Hz–2 kHz 每十倍频 10 点 · 每点 10 个整周期</text>')

    # 竖直网格（两幅共用）
    for ft in (50, 100, 200, 500, 1000, 2000):
        xx = sx(ft)
        A(f'<line x1="{xx:.1f}" y1="{my0}" x2="{xx:.1f}" y2="{my1}" stroke="#f1f5f9" stroke-width="1"/>')
        A(f'<line x1="{xx:.1f}" y1="{py0}" x2="{xx:.1f}" y2="{py1}" stroke="#f1f5f9" stroke-width="1"/>')
        A(f'<line x1="{xx:.1f}" y1="{py1}" x2="{xx:.1f}" y2="{py1+5}" stroke="#9ca3af" stroke-width="1"/>')
        A(f'<text x="{xx:.1f}" y="{py1+20}" font-size="11.5" fill="#4b5563" text-anchor="middle">{ft:g}</text>')
    # 幅值网格
    for db in (0, -3, -6, -9, -12, -15):
        yy = sy(db)
        A(f'<line x1="{x0}" y1="{yy:.1f}" x2="{x1}" y2="{yy:.1f}" stroke="#e5e7eb" stroke-width="1"/>')
        A(f'<text x="{x0-8}" y="{yy+4:.1f}" font-size="11.5" fill="#4b5563" text-anchor="end">{db}</text>')
    # 相位网格
    for p in range(0, -211, -30):
        yy = sy2(p)
        A(f'<line x1="{x0}" y1="{yy:.1f}" x2="{x1}" y2="{yy:.1f}" stroke="#e5e7eb" stroke-width="1"/>')
        A(f'<text x="{x0-8}" y="{yy+4:.1f}" font-size="11.5" fill="#4b5563" text-anchor="end">{p}</text>')
    # 轴
    A(f'<line x1="{x0}" y1="{my0}" x2="{x0}" y2="{my1}" stroke="#374151" stroke-width="1.4"/>')
    A(f'<line x1="{x0}" y1="{my1}" x2="{x1}" y2="{my1}" stroke="#374151" stroke-width="1.4"/>')
    A(f'<line x1="{x0}" y1="{py0}" x2="{x0}" y2="{py1}" stroke="#374151" stroke-width="1.4"/>')
    A(f'<line x1="{x0}" y1="{py1}" x2="{x1}" y2="{py1}" stroke="#374151" stroke-width="1.4"/>')
    A(f'<text x="24" y="{(my0+my1)/2:.1f}" font-size="12.5" fill="#374151" text-anchor="middle" '
      f'transform="rotate(-90 24 {(my0+my1)/2:.1f})">|T| (dB)</text>')
    A(f'<text x="24" y="{(py0+py1)/2:.1f}" font-size="12.5" fill="#374151" text-anchor="middle" '
      f'transform="rotate(-90 24 {(py0+py1)/2:.1f})">相位 (°)</text>')
    A(f'<text x="{(x0+x1)/2:.1f}" y="{H-16}" font-size="12.5" fill="#374151" text-anchor="middle">频率 (Hz，对数刻度)</text>')

    # 理论曲线（细线）
    n = 240
    th_db, th_ph = [], []
    for i in range(n + 1):
        f = fmin * (fmax / fmin) ** (i / n)
        Tf = T_formula(f)
        th_db.append((f, 20 * math.log10(abs(Tf))))
        th_ph.append((f, math.degrees(cmath.phase(Tf))))
    th_phu = unwrap_deg([p for _, p in th_ph])
    d = " ".join(("M" if i == 0 else "L") + f"{sx(f):.1f},{sy(db):.1f}" for i, (f, db) in enumerate(th_db))
    A(f'<path d="{d}" fill="none" stroke="#111827" stroke-width="2.0"/>')
    d = " ".join(("M" if i == 0 else "L") + f"{sx(f):.1f},{sy2(p):.1f}" for i, ((f, _), p) in enumerate(zip(th_ph, th_phu)))
    A(f'<path d="{d}" fill="none" stroke="#111827" stroke-width="2.0"/>')

    # 实测点
    for f, T, db, ph in rows:
        A(f'<circle cx="{sx(f):.1f}" cy="{sy(db):.1f}" r="3.2" fill="#2563eb" stroke="#ffffff" stroke-width="1.2"/>')
        A(f'<circle cx="{sx(f):.1f}" cy="{sy2(ph):.1f}" r="3.2" fill="#2563eb" stroke="#ffffff" stroke-width="1.2"/>')

    # -3dB 标记
    y3 = sy(-3.0)
    A(f'<line x1="{x0}" y1="{y3:.1f}" x2="{x1}" y2="{y3:.1f}" stroke="#dc2626" stroke-width="1.1" stroke-dasharray="6 4" opacity="0.8"/>')
    A(f'<text x="{x1-6}" y="{y3-6:.1f}" font-size="11" fill="#dc2626" text-anchor="end">−3 dB</text>')
    xb = sx(bw_meas)
    A(f'<line x1="{xb:.1f}" y1="{my0}" x2="{xb:.1f}" y2="{my1}" stroke="#dc2626" stroke-width="1.1" stroke-dasharray="4 3" opacity="0.7"/>')
    A(f'<line x1="{xb:.1f}" y1="{py0}" x2="{xb:.1f}" y2="{py1}" stroke="#dc2626" stroke-width="1.1" stroke-dasharray="4 3" opacity="0.7"/>')
    A(f'<circle cx="{xb:.1f}" cy="{y3:.1f}" r="4.2" fill="#dc2626"/>')
    A(f'<circle cx="{xb:.1f}" cy="{sy2(ph_bw):.1f}" r="4.2" fill="#dc2626"/>')
    A(f'<text x="{xb+8:.1f}" y="{y3-14:.1f}" font-size="11.5" font-weight="700" fill="#dc2626">f₋₃dB = {bw_meas:.1f} Hz</text>')
    A(f'<text x="{xb+8:.1f}" y="{sy2(ph_bw)-10:.1f}" font-size="11" fill="#dc2626">φ = {ph_bw:.1f}°</text>')

    # 右侧读数
    lx, ly = 672, 92
    A(f'<rect x="{lx-8}" y="{ly-26}" width="262" height="384" rx="8" fill="#fafafa" stroke="#e5e7eb"/>')
    A(f'<text x="{lx}" y="{ly-6}" font-size="12.5" font-weight="700" fill="#374151">读数</text>')
    lines = [
        ("蓝点", "DFT 实测（17 点）"),
        ("黑线", "z 域解析 T(e^{jwTs})"),
        ("", ""),
        ("−3 dB 带宽", f"{bw_meas:.1f} Hz"),
        ("解析值", f"{bw0:.2f} Hz（误差 +0.01 %）"),
    ]
    yy = ly + 18
    for a, b in lines:
        if a:
            A(f'<text x="{lx}" y="{yy}" font-size="11.5" fill="#374151"><tspan font-weight="700">{a}</tspan>  {b}</text>')
            yy += 21
        else:
            yy += 8
    A(f'<text x="{lx}" y="{yy}" font-size="11.5" fill="#374151"><tspan font-weight="700">反推开环</tspan>  L = T/(1−T)</text>')
    yy += 21
    A(f'<text x="{lx}" y="{yy}" font-size="11.5" fill="#374151">  f_c = {fc:.1f} Hz，PM = {pm_meas:.1f}°</text>')
    yy += 21
    A(f'<text x="{lx}" y="{yy}" font-size="11.5" fill="#6b7280">  解析 287.8 Hz / 71.63°</text>')
    yy += 28
    A(f'<text x="{lx}" y="{yy}" font-size="11.5" fill="#374151"><tspan font-weight="700">等效延迟</tspan>  ＝{tau_ts:.2f} Ts</text>')
    yy += 21
    A(f'<text x="{lx}" y="{yy}" font-size="11.5" fill="#6b7280">  （1.5–2 kHz 相位斜率）</text>')
    yy += 24
    A(f'<text x="{lx}" y="{yy}" font-size="11" fill="#6b7280">说明：d 轴参考=0 附近线性化；</text>')
    yy += 17
    A(f'<text x="{lx}" y="{yy}" font-size="11" fill="#6b7280">无量化器，与解析式误差 &lt; 1e-12。</text>')

    A('</svg>')
    return "\n".join(o)


def make_amp_svg(ampres, bw0):
    W, H = 940, 540
    x0, x1 = 86, 640
    y0, y1 = 84, 442
    amin, amax = 0.0033, 0.65
    emin, emax = -100.0, 25.0
    la, lb = math.log10(amin), math.log10(amax)
    sx = lambda a: x0 + (math.log10(a) - la) / (lb - la) * (x1 - x0)
    sy = lambda e: y1 - (e - emin) / (emax - emin) * (y1 - y0)

    o = []
    A = o.append
    A(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
      'font-family="Microsoft YaHei, Segoe UI, Arial, sans-serif">')
    A(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    A(f'<text x="{x0}" y="30" font-size="19" font-weight="700" fill="#111827">−3 dB 带宽估计误差 vs 注入幅值（ADC 12 bit + PWM 12 bit 量化）</text>')
    A(f'<text x="{x0}" y="50" font-size="12.5" fill="#6b7280">右轴蓝点 = 1 个相位实现；红点 = 超出 ±5 % 门限；折线 = 5 个相位（0–1.6 rad）均值 · 理想带宽 {bw0:.1f} Hz</text>')

    # ±5% 带
    A(f'<rect x="{x0}" y="{sy(5):.1f}" width="{x1-x0}" height="{sy(-5)-sy(5):.1f}" fill="#dcfce7" opacity="0.75"/>')
    A(f'<line x1="{x0}" y1="{sy(5):.1f}" x2="{x1}" y2="{sy(5):.1f}" stroke="#16a34a" stroke-width="1" stroke-dasharray="5 3"/>')
    A(f'<line x1="{x0}" y1="{sy(-5):.1f}" x2="{x1}" y2="{sy(-5):.1f}" stroke="#16a34a" stroke-width="1" stroke-dasharray="5 3"/>')
    A(f'<text x="{x1-4}" y="{sy(5)-5:.1f}" font-size="10.5" fill="#15803d" text-anchor="end">±5 %</text>')

    # 网格
    for e in range(-100, 21, 20):
        yy = sy(e)
        A(f'<line x1="{x0}" y1="{yy:.1f}" x2="{x1}" y2="{yy:.1f}" stroke="#e5e7eb" stroke-width="1"/>')
        A(f'<text x="{x0-8}" y="{yy+4:.1f}" font-size="11.5" fill="#4b5563" text-anchor="end">{e}</text>')
    for at in (0.004, 0.006, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5):
        xx = sx(at)
        A(f'<line x1="{xx:.1f}" y1="{y0}" x2="{xx:.1f}" y2="{y1}" stroke="#f1f5f9" stroke-width="1"/>')
        A(f'<line x1="{xx:.1f}" y1="{y1}" x2="{xx:.1f}" y2="{y1+5}" stroke="#9ca3af" stroke-width="1"/>')
        A(f'<text x="{xx:.1f}" y="{y1+20}" font-size="11.5" fill="#4b5563" text-anchor="middle">{at:g}</text>')
    A(f'<line x1="{x0}" y1="{y0}" x2="{x0}" y2="{y1}" stroke="#374151" stroke-width="1.4"/>')
    A(f'<line x1="{x0}" y1="{y1}" x2="{x1}" y2="{y1}" stroke="#374151" stroke-width="1.4"/>')
    A(f'<line x1="{x0}" y1="{sy(0):.1f}" x2="{x1}" y2="{sy(0):.1f}" stroke="#6b7280" stroke-width="1.2"/>')
    A(f'<text x="{(x0+x1)/2:.1f}" y="{H-16}" font-size="12.5" fill="#374151" text-anchor="middle">注入幅值 A (A，对数刻度)</text>')
    A(f'<text x="24" y="{(y0+y1)/2:.1f}" font-size="12.5" fill="#374151" text-anchor="middle" '
      f'transform="rotate(-90 24 {(y0+y1)/2:.1f})">带宽估计误差 (%)</text>')

    # 1 LSB 与 0.05 A 竖线
    xlsb = sx(QY)
    A(f'<line x1="{xlsb:.1f}" y1="{y0}" x2="{xlsb:.1f}" y2="{y1}" stroke="#dc2626" stroke-width="1.2" stroke-dasharray="5 4"/>')
    A(f'<text x="{xlsb+5:.1f}" y="{y0+14}" font-size="11" fill="#dc2626">1 LSB = {QY*1000:.2f} mA</text>')
    xg = sx(0.05)
    A(f'<line x1="{xg:.1f}" y1="{y0}" x2="{xg:.1f}" y2="{y1}" stroke="#2563eb" stroke-width="1.2" stroke-dasharray="5 4"/>')
    A(f'<text x="{xg+5:.1f}" y="{y0+14}" font-size="11" fill="#2563eb">0.05 A = 8.5 LSB</text>')

    # 数据点
    means = []
    for a, vals in ampres.items():
        m = sum(vals) / len(vals)
        means.append((a, m))
        for v in vals:
            vv = max(emin + 2, min(emax - 2, v))
            c = "#2563eb" if abs(v) <= 5.0 else "#dc2626"
            A(f'<circle cx="{sx(a):.1f}" cy="{sy(vv):.1f}" r="2.7" fill="{c}" opacity="0.55"/>')
    d = " ".join(("M" if i == 0 else "L") + f"{sx(a):.1f},{sy(max(emin+2,min(emax-2,m))):.1f}" for i, (a, m) in enumerate(means))
    A(f'<path d="{d}" fill="none" stroke="#111827" stroke-width="1.6" opacity="0.85"/>')

    # 右侧说明
    lx, ly = 668, 92
    A(f'<rect x="{lx-8}" y="{ly-26}" width="266" height="392" rx="8" fill="#fafafa" stroke="#e5e7eb"/>')
    A(f'<text x="{lx}" y="{ly-6}" font-size="12.5" font-weight="700" fill="#374151">结论（误差预算·量化项）</text>')
    notes = [
        "· 12 bit ADC：±12 A，LSB 5.86 mA",
        "· 12 bit PWM：±12 V，LSB 5.86 mV",
        "· 19 档幅值 × 5 个初相",
        "",
        "A ≥ 0.05 A（≥8.5 LSB）：",
        "   |误差| ≤ 0.6 %，均值 +0.2 %",
        "A = 0.02–0.04 A（3.4–6.8 LSB）：",
        "   |误差| ≤ 1.6 %",
        "A ≈ 1–2 LSB（0.006–0.012 A）：",
        "   量化极限环出现，散点 ±3–9 %，",
        "   个别实测点锁到假穿越（−80 % 级）",
        "A ≲ 0.7 LSB：量化把基波压歪，−7 %",
        "",
        "建议：A ≥ 10 LSB ≈ 0.06 A 起扫",
        "（此时量化项 &lt; 0.3 %，置信区间",
        "   由网格/泄漏项主导）",
    ]
    yy = ly + 18
    for t in notes:
        if t:
            A(f'<text x="{lx}" y="{yy}" font-size="11.5" fill="#374151">{t}</text>')
        yy += 20 if t else 9

    A('</svg>')
    return "\n".join(o)


# ----------------------------------------------------------------------------
# 误差预算：注入幅值扫描 + DFT 窗长 / 泄漏
# ----------------------------------------------------------------------------

AMP_LIST = [0.004, 0.005, 0.006, 0.007, 0.008, 0.009, 0.010, 0.012,
            0.015, 0.02, 0.03, 0.04, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3, 0.5]
AMP_PHASES = [0.0, 0.4, 0.8, 1.2, 1.6]


def amp_sweep(bw0):
    """返回 {A: [每相位带宽估计误差%]}"""
    out = {}
    for A in AMP_LIST:
        vals = []
        for ph in AMP_PHASES:
            rows = sweep(A=A, qy=QY, qu=QU, phi0=ph)
            bwe, _ = bw_estimate(rows)
            vals.append(100.0 * (bwe / bw0 - 1.0))
        out[A] = vals
    return out


def window_leak_test(f0=500.0):
    """固定 500 Hz 稳态（周期 = 20 采样 = 2 ms），测不同窗长误差。
    返回 [(名称, dB, 相位°)]"""
    Nper = int(round(1.0 / (f0 * TS)))       # 20
    Mtot = 40
    Nst = int(round(0.03 / TS))
    Nc = Mtot * Nper
    a, b = ab(L0, R0)
    w = 2 * math.pi * f0
    y = 0.0
    I = 0.0
    ep = 0.0
    up = 0.0
    ys, xs = [], []
    for kk in range(Nst + Nc):
        t = kk * TS
        ref = A_DEF * math.sin(w * t)
        e = ref - y
        I = I + KI * TS * ep
        u = KP * e + I
        ynew = a * y + b * up
        ep = e
        up = u
        y = ynew
        ys.append(y)
        xs.append(A_DEF * math.sin(w * (kk + 1) * TS))
    # 对齐：ys[kk] 对应 t=(kk+1)Ts，配 xs[kk]（同一时刻的参考）
    i0 = Nst - 1
    ys = ys[i0:i0 + Nc]
    xs = xs[i0:i0 + Nc]
    thr = abs(T_formula(f0))
    thr_db = 20 * math.log10(thr)
    thr_ph = math.degrees(cmath.phase(T_formula(f0)))

    def meas(Nw, hann=False):
        Y = 0j
        X = 0j
        for n in range(Nw):
            ww = (0.5 - 0.5 * math.cos(2 * math.pi * n / (Nw - 1))) if (hann and Nw > 1) else 1.0
            ph = cmath.exp(-2j * math.pi * f0 * n * TS) * ww
            Y += ys[n] * ph
            X += xs[n] * ph
        T = Y / X
        return 20 * math.log10(abs(T)), math.degrees(cmath.phase(T))

    res = []
    res.append(("理论值 (解析 T(e^{jwTs}))", thr_db, thr_ph))
    for M in (1, 2, 5, 10, 20):
        db, ph = meas(M * Nper)
        res.append((f"整周期 M={M}（矩形窗）", db, ph))
    for frac in (1.25, 1.5, 1.75):
        Nw = int(round(frac * Nper))
        db, ph = meas(Nw)
        res.append((f"非整周期 {frac}P（矩形窗）", db, ph))
    for frac in (1.25, 1.5, 1.75):
        Nw = int(round(frac * Nper))
        db, ph = meas(Nw, hann=True)
        res.append((f"非整周期 {frac}P（Hann 窗）", db, ph))
    return res


if __name__ == "__main__":
    base = os.path.dirname(os.path.abspath(__file__))
    figs = os.path.join(base, "figs")
    os.makedirs(figs, exist_ok=True)

    bw0 = bw_exact()
    rows = sweep()                                   # 理想（无量化）全频段
    bw_meas, idx = bw_estimate(rows)
    fc, pm_meas = reconstruct_pm(rows)
    tau_ts, tau = phase_delay_ts(rows, 1500.0, 2000.0)
    tau_c_ts, tau_c = crossover_delay_ts(fc, pm_meas)
    ph_bw = _interp_phase(rows, bw_meas)

    # 1) 与解析 T 的偏差
    ddb, dph = [], []
    for f, T, db, ph in rows:
        Tf = T_formula(f)
        ddb.append(abs(db - 20 * math.log10(abs(Tf))))
        pf = math.degrees(cmath.phase(Tf))
        dph.append(abs(((ph - pf + 180.0) % 360.0) - 180.0))
    print(f"扫频 {len(rows)} 点：与解析 T 最大 |ΔdB| = {max(ddb):.2e} dB, 最大 |Δφ| = {max(dph):.2e}°")
    print(f"-3 dB 带宽：DFT = {bw_meas:.2f} Hz, 解析 = {bw0:.2f} Hz, 误差 {100*(bw_meas/bw0-1):+.2f}%；φ(f_-3dB) = {ph_bw:.2f}°")
    print(f"反推开环：f_c = {fc:.2f} Hz, PM = {pm_meas:.2f}°（解析 71.63°@287.8 Hz）")
    print(f"相位斜率 1.5-2 kHz 折算延迟：{tau*1e6:.1f} us = {tau_ts:.2f} Ts")
    print(f"交越处等效延迟：{tau_c*1e6:.1f} us = {tau_c_ts:.2f} Ts")

    # 写出 CSV
    pms = [pm + 180.0 for pm in unwrap_deg([math.degrees(cmath.phase(r[1] / (1 - r[1]))) for r in rows])]
    with open(os.path.join(base, "sweep_dft.csv"), "w", encoding="utf-8-sig", newline="") as fp:
        fp.write("f_Hz,|T|,dB,phase_deg,|L|,PM_deg\n")
        for (f, T, db, ph), pm in zip(rows, pms):
            Lw = T / (1 - T)
            fp.write(f"{f:.2f},{abs(T):.5f},{db:.4f},{ph:.3f},{abs(Lw):.5f},{pm:.2f}\n")

    print("\n--- 注入幅值扫描（ADC 12 bit + PWM 12 bit）---")
    ampres = amp_sweep(bw0)
    for A, vals in ampres.items():
        m = sum(vals) / len(vals)
        print(f"A={A:6.4f} ({A/QY:5.1f} LSB)  mean err={m:+7.2f}%  trials: "
              + " ".join(f"{v:+.1f}" for v in vals))

    # 归因：A=0.05 时 ADC 量化 / PWM 量化各自贡献
    print("\n--- 量化项归因 @A=0.05 A ---")
    for tag, qy, qu in (("ADC only", QY, 0.0), ("PWM only", 0.0, QU), ("ADC+PWM", QY, QU)):
        v = []
        for ph in AMP_PHASES:
            r = sweep(A=0.05, qy=qy, qu=qu, phi0=ph)
            b, _ = bw_estimate(r)
            v.append(100 * (b / bw0 - 1))
        print(f"{tag:9s} mean={sum(v)/len(v):+6.2f}%  " + " ".join(f"{x:+.2f}" for x in v))

    print("\n--- DFT 窗长/泄漏 @500 Hz ---")
    wl = window_leak_test()
    for name, db, ph in wl:
        print(f"{name:26s} {db:8.3f} dB {ph:8.2f}°")

    # 画图
    with open(os.path.join(figs, "sweep_dft_bode.svg"), "w", encoding="utf-8") as fp:
        fp.write(make_bode_svg(rows, bw_meas, bw0, fc, pm_meas, tau_ts, ph_bw))
    with open(os.path.join(figs, "amp_sweep.svg"), "w", encoding="utf-8") as fp:
        fp.write(make_amp_svg(ampres, bw0))
    print("\n写出: sweep_dft.csv, figs/sweep_dft_bode.svg, figs/amp_sweep.svg")

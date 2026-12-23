# -*- coding: utf-8 -*-
"""PM vs k：精确离散电流环的相位裕度曲线（纯 Python，无第三方依赖）

环路（与 current_loop_L1.slx 一致）：
    e_k = ref - y_k
    I_k = I_{k-1} + Ki*Ts*e_{k-1}
    u_k = Kp*e_k + I_k            ->  C(z) = Kp + Ki*Ts/(z-1)
    u_k 再经 1 拍 Unit Delay 才进 ZOH 对象
    P(z) = b / (z*(z-a)),  a=exp(-R*Ts/L), b=(1-a)/R
    L(z) = k * C(z) * P(z)        （P 里的 z^-1 = ZOH 半步，再乘 z^-1 = Unit Delay）
输出：
    pm_vs_k.csv        四工况各 k 的 PM、穿越频率
    figs/pm_vs_k.svg   第 7 章图（PM 随 k，标出四个 k_crit）
"""
import cmath
import math
import os

from verify_L1_discrete import growth   # 精确谱半径（特征值法）

TS = 1e-4
KP, KI = 1.9, 3770.0
CASES = [
    # name, L, R, color, 中文名
    ("base", 1e-3, 2.0, "#1f2937", "基线 L=1 mH, R=2 Ω"),
    ("L-25%", 0.75e-3, 2.0, "#2563eb", "L−25% (0.75 mH)"),
    ("L+25%", 1.25e-3, 2.0, "#ea580c", "L+25% (1.25 mH)"),
    ("R+40%", 1e-3, 2.8, "#059669", "R+40% (2.8 Ω)"),
]
FMTS = ["%.5f", "%.4f", "%.4f", "%.4f"]


def loop(k, L, R, w):
    """返回开环频率响应 L(e^{jwTs})"""
    a = math.exp(-R * TS / L)
    b = (1 - a) / R
    z = cmath.exp(1j * w * TS)
    C = KP * k + KI * k * TS / (z - 1.0)
    P = b / (z * (z - a))
    return C * P


def pm(k, L, R):
    """相位裕度(°)、穿越频率(Hz)。从低频向 Nyquist 找第一个 |L|=1 的穿越，二分求根。"""
    w0, w1 = 2 * math.pi * 5.0, math.pi / TS
    n = 4000
    prev = None
    for i in range(n + 1):
        w = w0 * (w1 / w0) ** (i / n)
        m = abs(loop(k, L, R, w))
        if prev is not None and prev[1] >= 1.0 > m:
            lo, hi = prev[0], w
            for _ in range(60):
                mid = math.sqrt(lo * hi)
                if abs(loop(k, L, R, mid)) > 1.0:
                    lo = mid
                else:
                    hi = mid
            root = math.sqrt(lo * hi)
            raw = math.degrees(cmath.phase(loop(k, L, R, root))) + 180.0
            p = (raw + 180.0) % 360.0 - 180.0  # 归一到 (-180, 180]
            return p, root / (2 * math.pi)
        prev = (w, m)
    return None, None


def kcrit(L, R):
    """精确离散 4 状态模型的临界 k（谱半径 = 1）"""
    lo, hi = 1.0, 15.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if growth(mid, L=L, R=R) < 1.0:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def make_svg(data, kcs):
    """纯 SVG 折线图：白底、四曲线、PM=0 线、k_crit 圆点 + 右侧图例"""
    W, H = 940, 520
    x0, x1, y0, y1 = 78, 700, 64, 448
    kmin, kmax = 1.0, 7.3
    pmin, pmax = -10.0, 90.0
    sx = lambda k: x0 + (k - kmin) / (kmax - kmin) * (x1 - x0)
    sy = lambda p: y1 - (p - pmin) / (pmax - pmin) * (y1 - y0)
    out = []
    A = out.append
    A(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
      'font-family="Microsoft YaHei, Segoe UI, Arial, sans-serif">')
    A(f'<rect x="0" y="0" width="{W}" height="{H}" fill="#ffffff"/>')
    A(f'<text x="{x0}" y="30" font-size="19" font-weight="700" fill="#111827">相位裕度随增益倍数 k 的变化（精确离散环路）</text>')
    A(f'<text x="{x0}" y="50" font-size="12.5" fill="#6b7280">PI + 1 拍 Unit Delay + ZOH 对象 · Ts = 0.1 ms · Kp = 1.9, Ki = 3770 · '
      '圆点 = 谱半径 ρ = 1 的临界增益 k_crit</text>')

    # 网格与刻度
    for p in range(0, 91, 10):
        y = sy(p)
        A(f'<line x1="{x0}" y1="{y:.1f}" x2="{x1}" y2="{y:.1f}" stroke="#e5e7eb" stroke-width="1"/>')
        A(f'<text x="{x0-8}" y="{y+4:.1f}" font-size="11.5" fill="#4b5563" text-anchor="end">{p}</text>')
    for kt in [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0]:
        x = sx(kt)
        A(f'<line x1="{x:.1f}" y1="{y0}" x2="{x:.1f}" y2="{y1}" stroke="#f3f4f6" stroke-width="1"/>')
        A(f'<line x1="{x:.1f}" y1="{y1}" x2="{x:.1f}" y2="{y1+5}" stroke="#9ca3af" stroke-width="1"/>')
        A(f'<text x="{x:.1f}" y="{y1+20}" font-size="11.5" fill="#4b5563" text-anchor="middle">{kt:g}</text>')
    # 坐标轴
    A(f'<line x1="{x0}" y1="{y0}" x2="{x0}" y2="{y1}" stroke="#374151" stroke-width="1.4"/>')
    A(f'<line x1="{x0}" y1="{y1}" x2="{x1}" y2="{y1}" stroke="#374151" stroke-width="1.4"/>')
    # PM=0 线
    yz = sy(0.0)
    A(f'<line x1="{x0}" y1="{yz:.1f}" x2="{x1}" y2="{yz:.1f}" stroke="#9ca3af" stroke-width="1.2" stroke-dasharray="6 4"/>')
    A(f'<text x="{x0+8}" y="{yz-8:.1f}" font-size="11.5" fill="#6b7280">PM = 0°（稳定边界）</text>')
    A(f'<text x="{(x0+x1)/2:.1f}" y="492" font-size="12.5" fill="#374151" text-anchor="middle">增益倍数 k</text>')
    A(f'<text x="20" y="{(y0+y1)/2:.1f}" font-size="12.5" fill="#374151" text-anchor="middle" '
      f'transform="rotate(-90 20 {(y0+y1)/2:.1f})">相位裕度 PM (°)</text>')

    # 曲线（按 y 裁剪到下界）
    for (name, L, R, color, label), pts in zip(CASES, data):
        seg = []
        for k, p, f in pts:
            if p is None or p < pmin:
                break
            seg.append((sx(k), sy(p)))
        if len(seg) > 1:
            d = " ".join(("M" if i == 0 else "L") + f"{x:.1f},{y:.1f}" for i, (x, y) in enumerate(seg))
            A(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="2.4" stroke-linejoin="round"/>')

    # k_crit 圆点 + 标签（交错放置避免重叠）
    dy = {"L-25%": -11, "base": -11, "R+40%": 14, "L+25%": 14}
    for (name, L, R, color, label), kc in zip(CASES, kcs):
        px, py = sx(kc), sy(0.0)
        A(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="4.6" fill="{color}" stroke="#ffffff" stroke-width="1.6"/>')
        A(f'<line x1="{px:.1f}" y1="{py:.1f}" x2="{px:.1f}" y2="{py+ (26 if dy[name]>0 else -24):.1f}" '
          f'stroke="{color}" stroke-width="1" opacity="0.55"/>')
        A(f'<text x="{px:.1f}" y="{py+dy[name]:.1f}" font-size="11" font-weight="700" fill="{color}" '
          f'text-anchor="middle">{kc:.3f}</text>')

    # 右侧图例
    lx, ly = 726, 95
    A(f'<rect x="{lx-10}" y="{ly-24}" width="200" height="236" rx="8" fill="#fafafa" stroke="#e5e7eb"/>')
    A(f'<text x="{lx}" y="{ly-6}" font-size="12" font-weight="700" fill="#374151">工况</text>')
    for i, ((name, L, R, color, label), kc) in enumerate(zip(CASES, kcs)):
        yy = ly + 24 + i * 52
        A(f'<line x1="{lx}" y1="{yy-4}" x2="{lx+22}" y2="{yy-4}" stroke="{color}" stroke-width="3"/>')
        A(f'<circle cx="{lx+11}" cy="{yy-4}" r="3.4" fill="{color}" stroke="#fff" stroke-width="1"/>')
        A(f'<text x="{lx+30}" y="{yy}" font-size="12" font-weight="600" fill="#111827">{label.split(" (")[0]}</text>')
        A(f'<text x="{lx+30}" y="{yy+17}" font-size="11" fill="#6b7280">k_crit = {kc:.3f}</text>')

    A('</svg>')
    return "\n".join(out)


def main():
    base = os.path.dirname(os.path.abspath(__file__))
    kcs = [kcrit(L, R) for _, L, R, _, _ in CASES]

    # k 网格（CSV）
    k_grid = [1.0 + 0.05 * i for i in range(int((7.3 - 1.0) / 0.05) + 1)]
    rows = []
    data = []
    for (name, L, R, color, label) in CASES:
        pts = []
        for k in k_grid:
            p, f = pm(k, L, R)
            pts.append((k, p, f))
        data.append(pts)

    with open(os.path.join(base, "pm_vs_k.csv"), "w", encoding="utf-8-sig", newline="") as fp:
        fp.write("k")
        for name, *_ in CASES:
            fp.write(f",PM_{name},fc_Hz_{name}")
        fp.write("\n")
        for i, k in enumerate(k_grid):
            fp.write(f"{k:.2f}")
            for pts in data:
                p, f = pts[i][1], pts[i][2]
                fp.write(f",{'' if p is None else f'{p:.3f}'},{'' if f is None else f'{f:.2f}'}")
            fp.write("\n")

    os.makedirs(os.path.join(base, "figs"), exist_ok=True)
    svg = make_svg(data, kcs)
    with open(os.path.join(base, "figs", "pm_vs_k.svg"), "w", encoding="utf-8") as fp:
        fp.write(svg)

    print("工况        k_crit(模型)   PM(k=1)   fc(k=1) Hz   PM(k=1)/k_crit")
    for (name, L, R, color, label), kc in zip(CASES, kcs):
        p1, f1 = pm(1.0, L, R)
        print(f"{name:10s}  {kc:8.4f}     {p1:6.2f}°   {f1:8.1f}     {p1/(kc-1):7.2f} °/k")
    print("\n基线各 k 的 PM：")
    for k in [1, 2, 3, 4, 5, 5.5, 5.7, 5.75, 5.78]:
        p, f = pm(k, 1e-3, 2.0)
        print(f"  k={k:<5} PM={p:6.2f}°  fc={f:7.1f} Hz")
    print("\n写出: pm_vs_k.csv, figs/pm_vs_k.svg")


if __name__ == "__main__":
    main()

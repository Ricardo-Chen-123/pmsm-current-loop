# -*- coding: utf-8 -*-
"""环路鲁棒性指标补算：Ms / Mt / GM / 多交越检查（纯 Python，无第三方依赖）

对应《频域分析 | 如何从一张 Bode 图设计控制器？》的四个闭环通道与最大灵敏度：
    S = 1/(1+L),  T = L/(1+L),  CS = C/(1+L),  PS = P/(1+L)
本脚本只算频域模型本身，不重复扫频注入：
    Ms = max|1/(1+L)|      灵敏度峰值（越小越鲁棒；工程常取 < 1.7~2）
    Mt = max|L/(1+L)|      闭环幅值峰值（谐振峰）
    GM = -20log10|L| @ ∠L = -180°（取所有负实轴穿越中最差的一个）
    多交越：|L|=1 的穿越次数与每个穿越点的局部 PM
其余链路与 pm_vs_k.py 完全一致（k=1，Kp=1.9, Ki=3770, Ts=100us, 1 拍 Unit Delay + ZOH）。

输出：results/loop_margins.csv，并打印四工况对照表。
"""
import cmath
import math
import os

from pm_vs_k import CASES, TS, kcrit, loop

F_LO = 0.5
N_GRID = 20000


def _grid():
    nq = 0.5 / TS  # Nyquist = 5 kHz
    return [F_LO * (nq / F_LO) ** (i / N_GRID) for i in range(N_GRID + 1)]


def _bisect_root(fn, lo, hi, it=60):
    flo = fn(lo)
    for _ in range(it):
        mid = math.sqrt(lo * hi)
        fm = fn(mid)
        if (flo > 0) == (fm > 0):
            lo, flo = mid, fm
        else:
            hi = mid
    return math.sqrt(lo * hi)


def _unwrap(vals):
    out = [vals[0]]
    for v in vals[1:]:
        d = v - out[-1]
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        out.append(out[-1] + d)
    return out


def _refine_peak(fn, x0, x1, it=80):
    """golden-section 在 [x0, x1] 上最大化 fn"""
    gr = (math.sqrt(5.0) - 1.0) / 2.0
    a, b = x0, x1
    c = b - gr * (b - a)
    d = a + gr * (b - a)
    for _ in range(it):
        if fn(c) > fn(d):
            b = d
        else:
            a = c
        c = b - gr * (b - a)
        d = a + gr * (b - a)
    return (a + b) / 2.0


def analyze(L, R):
    fs = _grid()
    Lv = [loop(1.0, L, R, 2 * math.pi * f) for f in fs]
    Tv = [x / (1.0 + x) for x in Lv]
    Sv = [1.0 / (1.0 + x) for x in Lv]

    ms_fn = lambda f: abs(1.0 / (1.0 + loop(1.0, L, R, 2 * math.pi * f)))
    mt_fn = lambda f: abs(loop(1.0, L, R, 2 * math.pi * f) / (1.0 + loop(1.0, L, R, 2 * math.pi * f)))

    # ---- Ms / Mt 峰值 ----
    ims = max(range(len(fs)), key=lambda i: abs(Sv[i]))
    imt = max(range(len(fs)), key=lambda i: abs(Tv[i]))
    f_ms = _refine_peak(ms_fn, fs[max(ims - 1, 0)], fs[min(ims + 1, len(fs) - 1)])
    f_mt = _refine_peak(mt_fn, fs[max(imt - 1, 0)], fs[min(imt + 1, len(fs) - 1)])
    ms = ms_fn(f_ms)
    mt = mt_fn(f_mt)

    # ---- |L| = 1 穿越（全部，含 0 dB 上下行）----
    mag = [abs(x) for x in Lv]
    ph_un = _unwrap([cmath.phase(x) for x in Lv])
    crossings = []
    for i in range(len(fs) - 1):
        if (mag[i] - 1.0) * (mag[i + 1] - 1.0) < 0:
            fc = _bisect_root(
                lambda f: abs(loop(1.0, L, R, 2 * math.pi * f)) - 1.0, fs[i], fs[i + 1])
            # 线性插值展开相位，局部 PM 归到 (-180, 180]
            t = (fc - fs[i]) / (fs[i + 1] - fs[i])
            ph = ph_un[i] + t * (ph_un[i + 1] - ph_un[i])
            pm = (180.0 + math.degrees(ph)) % 360.0
            if pm > 180.0:
                pm -= 360.0
            crossings.append((fc, pm))
    # 同向上穿/下穿都算一次；按频率升序
    crossings.sort()

    # ---- 负实轴穿越（GM）：Im(L) 变号且 Re(L)<0 ----
    imv = [x.imag for x in Lv]
    gms = []
    for i in range(len(fs) - 1):
        if mag[i] < 1e-3 or mag[i + 1] < 1e-3:
            continue  # 高频段 |L|≈0，振荡无物理意义
        if imv[i] * imv[i + 1] < 0:
            w = 2 * math.pi * _bisect_root(
                lambda f: loop(1.0, L, R, 2 * math.pi * f).imag, fs[i], fs[i + 1])
            val = loop(1.0, L, R, w)
            if val.real < 0:
                gms.append((-20.0 * math.log10(abs(val)), w / (2 * math.pi)))

    # ---- -3 dB 闭环带宽（|T| 首次跌破 1/sqrt(2)）----
    bw = None
    for i in range(len(fs) - 1):
        if abs(Tv[i]) >= 1.0 / math.sqrt(2.0) > abs(Tv[i + 1]):
            f3 = _bisect_root(
                lambda f: abs(loop(1.0, L, R, 2 * math.pi * f) /
                              (1.0 + loop(1.0, L, R, 2 * math.pi * f))) - 1.0 / math.sqrt(2.0),
                fs[i], fs[i + 1])
            bw = f3
            break

    return {
        "ms": ms, "f_ms": f_ms,
        "mt": mt, "f_mt": f_mt,
        "pm": crossings[0][1] if crossings else None,
        "fc": crossings[0][0] if crossings else None,
        "n_cross": len(crossings),
        "crossings": crossings,
        "gm_db": gms[0][0] if gms else None,
        "f180": gms[0][1] if gms else None,
        "gm_all": gms,
        "bw": bw,
        "k_crit": kcrit(L, R),
    }


def main():
    base = os.path.dirname(os.path.abspath(__file__))
    res_dir = os.path.join(base, "..", "results")
    os.makedirs(res_dir, exist_ok=True)

    rows = []
    print("工况        PM(°)  fc(Hz)  GM(dB)  f180(Hz)    Ms    Mt   BW(-3dB) 交越数  k_crit")
    for name, L, R, color, label in CASES:
        r = analyze(L, R)
        rows.append((name, r))
        print(f"{name:10s} {r['pm']:6.2f} {r['fc']:7.1f} {r['gm_db']:7.2f} {r['f180']:9.1f} "
              f"{r['ms']:6.3f} {r['mt']:6.3f} {r['bw']:9.1f} {r['n_cross']:5d}  {r['k_crit']:6.4f}")
        if r["n_cross"] > 1:
            print("   多交越：", ", ".join(f"{f:.1f}Hz/PM={p:.1f}°" for f, p in r["crossings"]))

    csv_path = os.path.join(res_dir, "loop_margins.csv")
    with open(csv_path, "w", encoding="utf-8-sig", newline="") as fp:
        fp.write("case,PM_deg,fc_Hz,GM_dB,f180_Hz,Ms,Mt,BW3dB_Hz,n_gain_crossings,k_crit\n")
        for name, r in rows:
            fp.write(f"{name},{r['pm']:.3f},{r['fc']:.2f},{r['gm_db']:.3f},{r['f180']:.1f},"
                     f"{r['ms']:.4f},{r['mt']:.4f},{r['bw']:.1f},{r['n_cross']},{r['k_crit']:.5f}\n")
    print(f"\n写出: {os.path.relpath(csv_path, base)}")


if __name__ == "__main__":
    main()

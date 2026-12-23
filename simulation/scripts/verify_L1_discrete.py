# -*- coding: utf-8 -*-
"""Level 1 离散电流环复算：失配工况 + k_crit 扫描（纯 Python，无依赖）
与 Simulink 模型 current_loop_L1.slx 对应：
  前向欧拉积分 I_k = I_{k-1} + Ki*Ts*e_{k-1}
  PID 输出经 1 拍延迟后作用到对象（ZOH）
  对象精确离散化 y_{k+1} = a*y_k + b*u_k, a=exp(-R*Ts/L), b=(1-a)/R
"""
import math

TS = 1e-4
KP, KI = 1.9, 3770.0
STEP_T = 0.005
REF = 3.0


def sim(L, R, k=1.0, lim=12.0, T=0.06, ref=REF):
    """返回 (峰值, 峰值时刻ms, 超调%, 上升10-90ms, 稳态末值)"""
    Kp, Ki = KP * k, KI * k
    a = math.exp(-R * TS / L)
    b = (1 - a) / R
    y = 0.0
    I = 0.0
    buf = [0.0]          # Unit Delay 1 拍
    e_prev = 0.0
    ys, ts = [], []
    tstep = int(round(STEP_T / TS))
    for i in range(int(T / TS)):
        e = (ref if i >= tstep else 0.0) - y
        I += Ki * TS * e_prev
        u = Kp * e + I
        if lim:
            if (u > lim and e > 0) or (u < -lim and e < 0):
                I -= Ki * TS * e_prev      # 钳位抗饱和
        e_prev = e
        u = Kp * e + I
        if lim:
            u = max(-lim, min(lim, u))
        uapp = buf.pop(0)
        buf.append(u)
        y = a * y + b * uapp
        ys.append(y)
        ts.append((i + 1) * TS)
        if abs(y) > 1e6:
            break
    pk = max(ys)
    tpk = ts[ys.index(pk)]
    t10 = next(t for t, v in zip(ts, ys) if v >= 0.3)
    t90 = next(t for t, v in zip(ts, ys) if v >= 0.9 * ref)
    return pk, tpk * 1000, 100 * (pk - ref) / ref, (t90 - t10) * 1000, ys[-1]


def _charpoly(A):
    """4x4 矩阵特征多项式系数 [c1,c2,c3,c4]（Faddeev–LeVerrier）。"""
    n = 4
    def mm(X, Y):
        return [[sum(X[i][m] * Y[m][j] for m in range(n)) for j in range(n)] for i in range(n)]
    B, c = None, []
    for m in range(1, n + 1):
        AB = [row[:] for row in A] if m == 1 else mm(A, B)
        ck = -sum(AB[i][i] for i in range(n)) / m
        c.append(ck)
        B = [[AB[i][j] + (ck if i == j else 0.0) for j in range(n)] for i in range(n)]
    return c


def _roots4(c):
    """x^4 + c1 x^3 + c2 x^2 + c3 x + c4 的 4 个复根（Durand–Kerner）。"""
    coeff = [1.0] + c
    def ev(z):
        s = 0j
        for a in coeff:
            s = s * z + a
        return s
    r = [0.4 + 0.9j, -0.7 + 0.3j, 0.2 - 0.8j, -0.5 - 0.2j]
    for _ in range(200):
        nr = []
        for i in range(4):
            den = 1 + 0j
            for j in range(4):
                if i != j:
                    den *= r[i] - r[j]
            nr.append(r[i] - ev(r[i]) / den)
        r = nr
    return r


def growth(k, N=4000, L=1e-3, R=2.0):
    """4 状态闭环谱半径（每拍包络增长因子）。
    精确特征值法：Faddeev–LeVerrier 求 4x4 闭环矩阵的特征多项式，Durand–Kerner 求根。
    N 参数仅为兼容旧调用保留，不参与计算。
    ⚠ 旧版用幂迭代 N=4000，因次主特征值接近 1 收敛很慢，k_crit 被低估约 0.004
    （5.7801 vs 真值 5.7830）；已改为精确特征值。"""
    Kp, Ki = KP * k, KI * k
    a = math.exp(-R * TS / L)
    b = (1 - a) / R
    A = [[a, 0.0, 0.0, b],
         [1.0, 0.0, 0.0, 0.0],
         [0.0, -Ki * TS, 1.0, 0.0],
         [-Kp, -Ki * TS, 1.0, 0.0]]
    return max(abs(z) for z in _roots4(_charpoly(A)))


if __name__ == "__main__":
    print(f"{'工况':10s}{'分母':16s}{'峰值':>8s}{'超调%':>7s}{'峰值时刻ms':>11s}{'上升ms':>8s}{'稳态':>8s}")
    for name, L, R in [("base", 1e-3, 2.0), ("L-25%", 0.75e-3, 2.0),
                       ("L+25%", 1.25e-3, 2.0), ("R+40%", 1e-3, 2.8)]:
        pk, tpk, ov, rise, end = sim(L, R)
        print(f"{name:10s}{f'[{L} {R}]':16s}{pk:8.4f}{ov:7.2f}{tpk:11.2f}{rise:8.2f}{end:8.4f}")

    print("\nk_crit 扫描（无限限幅，线性模型：4 状态增长因子 rho）")
    for k in [1, 2, 3, 4, 5, 5.5, 5.7, 5.8, 6]:
        ys = []
        Kp, Ki = KP * k, KI * k
        L, R = 1e-3, 2.0
        a = math.exp(-R * TS / L); b = (1 - a) / R
        y = I = 0.0; buf = [0.0]; e_prev = 0.0
        for i in range(1200):
            e = (REF if i >= 50 else 0.0) - y
            I += Ki * TS * e_prev
            u = Kp * e + I
            e_prev = e
            y = a * y + b * buf.pop(0)
            buf.append(u)
            ys.append(y)
            if abs(y) > 1e6:
                break
        late = ys[int(0.7 * len(ys)):]
        print(f"k={k:<4} amp={max(late)-min(late):.4f}  rho={growth(k):.5f}")

    lo, hi = 1.0, 10.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if growth(mid) < 1.0:
            lo = mid
        else:
            hi = mid
    print(f"exact discrete k_crit (|z|=1) = {(lo + hi) / 2:.4f}")
    print("连续近似（1.5Ts 延迟）预测 k_crit = 5.52，1Ts=8.27，2Ts=4.14")

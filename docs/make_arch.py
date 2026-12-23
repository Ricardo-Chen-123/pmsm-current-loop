# -*- coding: utf-8 -*-
"""Generate docs/architecture.svg for the repository README (no external deps)."""
import io, sys

FONT = "'Microsoft YaHei','Segoe UI',Arial,sans-serif"
W, H = 1300, 620
out = []
a = out.append

a(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
a('<defs>')
a('<marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
  '<path d="M0,0 L10,5 L0,10 z" fill="#475569"/></marker>')
a('<marker id="arg" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
  '<path d="M0,0 L10,5 L0,10 z" fill="#94a3b8"/></marker>')

a('</defs>')
a(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')

def box(x, y, w, h, title, sub, fill, stroke):
    a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" fill="{fill}" stroke="{stroke}" stroke-width="1.8"/>')
    if sub:
        a(f'<text x="{x+w/2}" y="{y+h/2-3}" text-anchor="middle" font-family="{FONT}" font-size="17" font-weight="600" fill="#0f172a">{title}</text>')
        a(f'<text x="{x+w/2}" y="{y+h/2+19}" text-anchor="middle" font-family="{FONT}" font-size="12.5" fill="#334155">{sub}</text>')
    else:
        a(f'<text x="{x+w/2}" y="{y+h/2+6}" text-anchor="middle" font-family="{FONT}" font-size="16.5" font-weight="600" fill="#0f172a">{title}</text>')

def group(x, y, w, h, title, fill, stroke):
    a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="14" fill="{fill}" stroke="{stroke}" stroke-width="1.5" stroke-dasharray="7 5"/>')
    a(f'<text x="{x+20}" y="{y+28}" font-family="{FONT}" font-size="15.5" font-weight="700" fill="#1e293b">{title}</text>')

def arrow(pts, label=None, lx=None, ly=None, dashed=False, color="#475569", marker="ar", rot=None, anchor="middle", fs=12.5):
    d = " ".join(f"{x},{y}" if i == 0 else f"L{x},{y}" for i, (x, y) in enumerate(pts))
    dash = ' stroke-dasharray="6 4"' if dashed else ''
    a(f'<path d="M{d}" fill="none" stroke="{color}" stroke-width="1.8"{dash} marker-end="url(#{marker})"/>')
    if label:
        tr = f' transform="rotate({rot} {lx} {ly})"' if rot else ''
        a(f'<text x="{lx}" y="{ly}" text-anchor="{anchor}" font-family="{FONT}" font-size="{fs}" fill="#475569"{tr}>{label}</text>')

# ---- containers ----
group(36, 50, 520, 380, "STM32F427 · 智能层（标定 / 自适应 / 自验证）", "#f5f9ff", "#93c5fd")
group(704, 50, 544, 380, "GW2A-18 · 硬实时层（Clarke/Park · 电流 PI · SVPWM）", "#f4fbf6", "#86efac")

# ---- MCU boxes ----
BLUE_F, BLUE_S = "#e0efff", "#3b82f6"
box(62, 96, 224, 64, "标定", "ADC 偏置/增益 · 电角度零点", BLUE_F, BLUE_S)
box(62, 196, 224, 64, "参数地图", "R(T) · Ld,Lq(I) · ψ", BLUE_F, BLUE_S)
box(62, 296, 224, 64, "增益调度 / 自适应", "在线写 Kp、Ki", "#dbeafe", BLUE_S)
box(344, 196, 192, 64, "自验证", "d 轴正弦注入 + DFT", "#eef6ff", BLUE_S)
box(344, 296, 192, 64, "误差预算", "带宽 / PM / 延迟报告", "#eef6ff", BLUE_S)

arrow([(174, 160), (174, 194)])
arrow([(174, 260), (174, 294)])
arrow([(440, 260), (440, 294)])

# ---- FPGA boxes ----
GREEN_F, GREEN_S = "#e3f8ea", "#16a34a"
box(724, 96, 504, 64, "AD7606 接口", "8ch 16-bit 同步采样：ia、ib、母线电压", GREEN_F, GREEN_S)
box(724, 196, 504, 72, "Clarke / Park · 电流 PI · 反 Park / SVPWM", None, "#dcfce7", GREEN_S)
box(724, 304, 504, 64, "互补 PWM + 死区", "逐周期过流保护 · 延迟计数", GREEN_F, GREEN_S)
arrow([(976, 160), (976, 194)])
arrow([(976, 268), (976, 302)])

# ---- MCU -> FPGA command path (routed below the containers) ----
arrow([(110, 360), (110, 452), (630, 452), (630, 250), (722, 250)],
      label="SPI/UART 双向：Kp、Ki、id/iq 给定与 ψ 下行 ｜ 遥测、故障状态上行", lx=352, ly=443, fs=11.8)

# ---- sampling path ADC -> SV (dashed) ----
arrow([(724, 122), (666, 122), (666, 220), (538, 220)], label="采样值 / 延迟计数", lx=682, ly=176,
      dashed=True, color="#94a3b8", marker="arg", rot=-90)

# ---- plant loop ----
box(866, 508, 220, 64, "PMSM + 磁编码器", "云台电机（被控对象）", "#fff7ed", "#f59e0b")
arrow([(976, 368), (976, 506)], label="三相 PWM", lx=988, ly=425, anchor="start")
arrow([(1086, 540), (1250, 540), (1250, 130), (1230, 130)], label="电流 / 角度反馈", lx=1264, ly=340,
      rot=-90, color="#475569")
a('</svg>')


svg = "\n".join(out)
p = sys.argv[1] if len(sys.argv) > 1 else "architecture.svg"
io.open(p, "w", encoding="utf-8").write(svg)
print("wrote", p)

# -*- coding: utf-8 -*-
"""Generate docs/architecture.svg for the P1 repository README (no external deps)."""
import html
import os

FONT = "'Microsoft YaHei','Segoe UI',Arial,sans-serif"
W, H = 1360, 830
out = []
a = out.append


def esc(s):
    return html.escape(str(s), quote=True)


def box(x, y, w, h, title, sub="", fill="#f8fafc", stroke="#64748b", fs=16):
    a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" fill="{fill}" stroke="{stroke}" stroke-width="1.8"/>')
    if sub:
        a(f'<text x="{x + w / 2}" y="{y + 25}" text-anchor="middle" font-family="{FONT}" font-size="{fs}" font-weight="600" fill="#0f172a">{esc(title)}</text>')
        for i, line in enumerate(sub.split("\n")):
            a(f'<text x="{x + w / 2}" y="{y + 45 + i * 17}" text-anchor="middle" font-family="{FONT}" font-size="12" fill="#334155">{esc(line)}</text>')
    else:
        a(f'<text x="{x + w / 2}" y="{y + h / 2 + 6}" text-anchor="middle" font-family="{FONT}" font-size="{fs}" font-weight="600" fill="#0f172a">{esc(title)}</text>')


def group(x, y, w, h, title, fill, stroke):
    a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="14" fill="{fill}" stroke="{stroke}" stroke-width="1.6" stroke-dasharray="7 5"/>')
    a(f'<text x="{x + 18}" y="{y + 26}" font-family="{FONT}" font-size="15" font-weight="700" fill="#1e293b">{esc(title)}</text>')


def arrow(pts, color="#475569", dashed=False):
    d = " ".join((f"{x},{y}" if i == 0 else f"L{x},{y}") for i, (x, y) in enumerate(pts))
    dash = ' stroke-dasharray="6 4"' if dashed else ''
    marker = "arg" if dashed else "ar"
    a(f'<path d="M{d}" fill="none" stroke="{color}" stroke-width="1.8"{dash} marker-end="url(#{marker})"/>')


def text(x, y, s, color="#475569", fs=12, anchor="middle", weight="400"):
    a(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-family="{FONT}" font-size="{fs}" font-weight="{weight}" fill="{color}">{esc(s)}</text>')


a(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
a('<defs>')
a('<marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
  '<path d="M0,0 L10,5 L0,10 z" fill="#475569"/></marker>')
a('<marker id="arg" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
  '<path d="M0,0 L10,5 L0,10 z" fill="#94a3b8"/></marker>')
a('</defs>')
a(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')

text(W / 2, 32, "P1 系统架构：PWM 中断态三低边采样映射与 FOC 无扰恢复", "#0f172a", 21, weight="700")
text(W / 2, 56, "目标平台：Nucleo-G474RE + DRV8323S/RS（SPI 6x PWM）三低边功率级　｜　无 FPGA、无外部 AD7606", "#475569", 13)

group(18, 74, 1324, 382, "信号链与中断路径（虚线 = 触发 / 状态反馈）", "#f8fafc", "#94a3b8")

# Row A: y=138..242
box(40, 138, 200, 104, "MCU 电流环控制层", "Clarke/Park → PI (d,q)\n策略 A/B/C/D + 圆限幅\nSVPWM", "#eff6ff", "#3b82f6", 16)
box(310, 138, 215, 104, "定时器与 Break 通路", "TIM1 CHx/CHxN 互补 PWM\nBKIN 清 MOE（AOE=0）\nOIS/OSSI 决定空闲电平", "#fef3c7", "#d97706", 15)
box(575, 138, 215, 104, "智能栅极驱动器", "DRV8323S/RS SPI 版\n6x PWM 模式、死区、CSA\nSPI COAST → 六管 Hi-Z", "#ecfdf5", "#10b981", 15)
box(845, 138, 215, 104, "三相逆变桥 + 分流电阻", "6 x MOSFET + 体二极管\n3 路低边 R_sh（约 7 mΩ）\nSOx = VREF/2 − G·Rsh·i_sh", "#fff7ed", "#ea580c", 14)
box(1110, 138, 210, 104, "PMSM + 编码器", "24 V 级小功率电机\n输出 Rs, Ls, ψf 与反电势\n编码器给出 θe 与 ωe", "#fdf4ff", "#c026d3", 15)

# Row B: y=296..368
box(40, 296, 200, 72, "PC 上位机与采集脚本", "参数下发 / 遥测 / 连发采集", "#ffffff", "#94a3b8", 15)
box(310, 296, 215, 72, "G4 ADC 注入组 + DMA", "TIM1 触发同步采样 SOx\n记录 ADC 与积分器快照", "#ffffff", "#64748b", 14)
box(575, 296, 470, 72, "独立测量基准（不进入闭环）", "电流探头测相电流真值 ＋ 高压差分探头测浮动节点电压", "#f1f5f9", "#475569", 14)

# Forward path (y=180)
arrow([(240, 180), (310, 180)])
text(275, 169, "vd/vq*", fs=11.5)
arrow([(525, 180), (575, 180)])
text(550, 169, "PWM", fs=11.5)
arrow([(790, 180), (845, 180)])
text(817, 169, "栅极", fs=11.5)
arrow([(1060, 180), (1110, 180)])
text(1085, 169, "三相", fs=11.5)

# Triggers from above right side of Timer and Driver (clear of group title)
arrow([(495, 110), (495, 136)], color="#b91c1c", dashed=True)
text(504, 124, "nFAULT / BKIN", "#b91c1c", 12, anchor="start")
arrow([(750, 110), (750, 136)], color="#b91c1c", dashed=True)
text(759, 124, "SPI COAST", "#b91c1c", 12, anchor="start")

# Sense path: Bridge -> ADC (y=268), ADC -> MCU via channel x=275
arrow([(950, 242), (950, 268), (418, 268), (418, 296)], color="#0369a1")
text(690, 260, "SOx（三相低边模拟输出）", "#0369a1", 12)
arrow([(310, 330), (275, 330), (275, 202), (240, 202)], color="#0369a1")
text(275, 248, "i_hat", "#0369a1", 11.5)

# UART between MCU and PC
arrow([(112, 242), (112, 296)])
arrow([(148, 296), (148, 242)])
text(130, 272, "UART", fs=11.5)

# Encoder feedback via channel x=252, horizontal y=396
arrow([(1215, 242), (1215, 396), (252, 396), (252, 224), (240, 224)], color="#7e22ce")
text(640, 388, "编码器角度/速度反馈：θe（Park/SVPWM）与 ωe（观测器交叉耦合项）", "#7e22ce", 12)

# Bridge topology feedback via channel x=294, horizontal y=424
arrow([(1060, 224), (1090, 224), (1090, 424), (294, 424), (294, 212), (240, 212)], color="#b45309", dashed=True)
text(640, 418, "实际桥拓扑反馈 bridge_mode：NORMAL / HIZ（Hi-Z 体二极管续流）/ LS_ON（三低边导通）", "#b45309", 12)

# Bottom panels
group(18, 474, 870, 340, "恢复策略对照（FocRecStrategy_t，由 FocCtrl_SetRecovery 选择）", "#f8fafc", "#64748b")
cards = [
    ("A：不冻结（基线）", "中断期 PI 照常积分\n暴露 windup 与失真反馈累积\n恢复跳变含积分偏移 + Kp·e+", "#fee2e2", "#ef4444"),
    ("B：冻结积分器", "中断期 I_d, I_q 保持不变\n消除积分 windup\n仍有恢复沿 Kp·e+ 比例电压突跳", "#fef9c3", "#eab308"),
    ("C：冻结 + 参考斜坡", "冻结积分器 + 恢复后 i_q* 斜坡\nPI 跟踪斜坡给定正常积分\n斜坡速率与恢复时间直接权衡", "#e0f2fe", "#0ea5e9"),
    ("D：解析积分器预置", "I_pre = sat(v_target) − Kp·e+\n含圆限幅投影后无扰衔接\nv_target 取中断前最后有效电压", "#dcfce7", "#22c55e"),
]
for i, (t, s, fill, stroke) in enumerate(cards):
    cx = 36 + (i % 2) * 420
    cy = 518 + (i // 2) * 144
    box(cx, cy, 404, 126, t, s, fill, stroke, 16)

group(904, 474, 438, 340, "模块二：拓扑感知开环电流观测器", "#f8fafc", "#64748b")
box(922, 518, 402, 152, "不用最后命令电压冒充桥端电压",
    "HIZ：v_x = −V_F (i>0) 或 V_DC+V_F (i<0)\nLS_ON：v_x = −R_leg·i_x（正阻尼）\n10 子步（10 µs）按电流符号切换支路积分\n正常态锚定有效采样初值", "#eff6ff", "#3b82f6", 14)
box(922, 686, 402, 110, "误差上界与定位纪律",
    "|e(t)| <= |e0|e^(−Rt/L) + (D/R)(1−e^(−Rt/L))\n默认只监测对照、不接管闭环反馈", "#f1f5f9", "#64748b", 14)

out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "architecture.svg")
with open(out_path, "w", encoding="utf-8") as f:
    f.write("\n".join(out) + "\n</svg>\n")
print("Wrote", out_path)

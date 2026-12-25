# -*- coding: utf-8 -*-
"""
PMSM 电流环上位机（桌面版，PySide6）

- 串口：pyserial 直连 STM32F427 USART2（USB-TTL，默认 115200 8N1）
- 协议：ASCII 行；支持 VOFA FireWater 纯数值帧与 name=value 命名帧
- 功能：实时多通道波形（按像素列 C 级 min/max 聚合、悬停读数、A/B 光标测 Δt/Δy）、
        0.2–20 s 时间窗、CSV 记录/缓存导出、文本命令下发（上下键历史）、配置记忆、
        内置 2 阶演示模式
- 运行：python pmsm_host.py   （打包见 build_exe.bat）
"""
import sys
import os
import csv
import math
import time
import threading
from bisect import bisect_left, bisect_right

from PySide6.QtCore import Qt, QThread, Signal, QTimer, QPointF, QRectF, QSettings
from PySide6.QtGui import (QPainter, QColor, QPen, QFont, QLinearGradient,
                           QPainterPath, QPolygonF)
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QFrame, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QComboBox, QLineEdit, QCheckBox, QPlainTextEdit,
    QSizePolicy, QFileDialog, QSpinBox, QMessageBox,
)
import serial
import serial.tools.list_ports

APP_TITLE = "PMSM 电流环上位机"
PALETTE = ["#38bdf8", "#f472b6", "#4ade80", "#facc15", "#a78bfa",
           "#fb923c", "#2dd4bf", "#f87171", "#e879f9", "#93c5fd"]
MAX_RING = 131072
MAX_REC = 300000
DEFAULT_NAMES = ["iq_ref", "iq", "id", "ia", "ib", "vbus"]

QSS = """
QWidget { color:#e6edf3; font-family:"Microsoft YaHei UI","Segoe UI"; font-size:13px; }
QMainWindow, QWidget#root { background:#0e131a; }
QFrame#header { background:#0f151e; border-bottom:1px solid #253244; }
QFrame#card, QFrame#chartCard, QFrame#cmdCard, QFrame#statCard {
    background:#151d28; border:1px solid #253244; border-radius:10px;
}
QLabel#logo { background:#38bdf8; color:#06202c; font-family:Consolas; font-size:11px;
    font-weight:800; border-radius:8px; padding:8px 6px; }
QLabel#appTitle { font-size:16px; font-weight:700; }
QLabel#appSub { color:#8b98a9; font-size:11px; }
QLabel#cardTitle { color:#8b98a9; font-size:11px; font-weight:700; letter-spacing:1px; }
QLabel#hint { color:#8b98a9; font-size:11px; }
QLabel#muted { color:#8b98a9; font-size:11px; }
QLabel#statKey { color:#8b98a9; font-size:11px; }
QLabel#statVal { font-family:Consolas; font-size:19px; font-weight:700; }
QLabel#chName { font-family:Consolas; font-size:12px; }
QLabel#chVal { font-family:Consolas; font-size:11px; color:#cbd5e1; }
QLabel#readout { font-family:Consolas; font-size:11px; color:#cbd5e1; }
QLabel#pill { font-size:11px; color:#8b98a9; background:#1a2431; border:1px solid #253244;
    border-radius:9px; padding:2px 8px; }
QComboBox, QLineEdit, QSpinBox {
    background:#1a2431; border:1px solid #253244; border-radius:6px; padding:5px 8px;
    selection-background-color:#22405a;
}
QComboBox:focus, QLineEdit:focus, QSpinBox:focus { border-color:#38bdf8; }
QComboBox::drop-down { border:none; width:18px; }
QComboBox QAbstractItemView { background:#1a2431; border:1px solid #253244;
    selection-background-color:#22405a; color:#e6edf3; outline:none; }
QPushButton { background:#1a2431; border:1px solid #253244; border-radius:6px; padding:6px 12px; }
QPushButton:hover { border-color:#3b4f68; background:#202c3c; }
QPushButton:pressed { background:#16202c; }
QPushButton#primary { background:#0ea5e9; border:none; color:#041824; font-weight:700; }
QPushButton#primary:hover { background:#38bdf8; }
QPushButton#demoOn { background:#facc15; border:none; color:#2a2200; font-weight:700; }
QPushButton#danger { border-color:#5a2a2a; color:#fca5a5; }
QPushButton:disabled { color:#64748b; }
QCheckBox { spacing:6px; background:transparent; }
QCheckBox::indicator { width:13px; height:13px; }
QPlainTextEdit#log { background:#0b1017; border:1px solid #253244; border-radius:8px;
    font-family:Consolas; font-size:11px; color:#9fb0c3; padding:5px; }
QScrollArea { background:transparent; border:none; }
QScrollBar:vertical { background:transparent; width:8px; margin:0; }
QScrollBar::handle:vertical { background:#2a394d; border-radius:4px; min-height:24px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height:0; }
"""


# ----------------------------------------------------------------------------
# 环形数据缓冲
# ----------------------------------------------------------------------------
class Ring:
    """按时间递增的多通道环形缓冲；各通道数组长度始终与时间轴一致。"""

    def __init__(self):
        self.t = []
        self.ch = []
        self.nan = []       # 每通道 NaN 计数（用于绘制快速路径）
        self.frames = 0

    def ensure(self, n):
        while len(self.ch) < n:
            self.ch.append([])
            self.nan.append(0)

    def push(self, t, vals):
        n_old = len(self.t)
        self.ensure(len(vals))
        # 运行中新增通道：先用 NaN 补齐已有历史，避免数组长度与时间轴错位
        for c in range(len(self.ch)):
            a = self.ch[c]
            gap = n_old - len(a)
            if gap > 0:
                a.extend([float("nan")] * gap)
                self.nan[c] = self.nan[c] + gap
        self.t.append(t)
        for c in range(len(self.ch)):
            v = vals[c] if c < len(vals) else float("nan")
            self.ch[c].append(v)
            if v != v:
                self.nan[c] = self.nan[c] + 1
        self.frames += 1
        if len(self.t) > MAX_RING:
            k = 16384
            del self.t[:k]
            for c in range(len(self.ch)):
                a = self.ch[c]
                dead = 0
                for v in a[:k]:
                    if v != v:
                        dead += 1
                del a[:k]
                self.nan[c] = self.nan[c] - dead

    def reset(self):
        self.t.clear()
        self.ch.clear()
        self.nan.clear()
        self.frames = 0

    def __len__(self):
        return len(self.t)

    def last_time(self):
        return self.t[-1] if self.t else 0.0


# ----------------------------------------------------------------------------
# 协议解析
# ----------------------------------------------------------------------------
def parse_names(text):
    import re
    arr = [s.strip() for s in re.split(r"[,，\s]+", text) if s.strip()]
    return arr or ["ch0"]


def _is_nan_token(s):
    return s.lower() in ("nan", "-nan", "+nan")


def parse_line(line):
    """返回 ('vals', [..]) / ('named', {name: val}) / None / 'error'"""
    line = line.strip()
    if not line:
        return None
    if line[0] in "$>":
        line = line[1:].strip()
    if not line:
        return None
    if "=" in line or ":" in line:
        out = {}
        for kv in line.split(","):
            kv = kv.strip()
            if not kv:
                continue
            sep = "=" if "=" in kv else ":"
            if sep not in kv:
                return "error"
            k, v = kv.split(sep, 1)
            k, v = k.strip(), v.strip()
            if not k:
                return "error"
            if _is_nan_token(v):
                num = float("nan")
            else:
                try:
                    num = float(v)
                except ValueError:
                    return "error"
            out[k] = num
        return ("named", out) if out else None
    vals = []
    for s in line.replace(";", ",").split(","):
        s = s.strip()
        if not s:
            continue
        if _is_nan_token(s):
            vals.append(float("nan"))
        else:
            try:
                vals.append(float(s))
            except ValueError:
                return "error"
    return ("vals", vals) if vals else None


# ----------------------------------------------------------------------------
# 串口线程
# ----------------------------------------------------------------------------
class SerialWorker(QThread):
    lines = Signal(list)
    error = Signal(str)

    def __init__(self, port, baud):
        super().__init__()
        self.port = port
        self.baud = baud
        self._stop = False
        self.ser = None
        self._wlock = threading.Lock()

    def run(self):
        try:
            # timeout 让空闲读取自然阻塞后返回，不再需要 sleep 轮询
            self.ser = serial.Serial(self.port, int(self.baud), timeout=0.05)
        except Exception as e:
            self.error.emit(str(e))
            return
        buf = bytearray()
        try:
            while not self._stop:
                try:
                    n = self.ser.in_waiting
                    data = self.ser.read(n if n > 0 else 1)
                except Exception as e:
                    if not self._stop:
                        self.error.emit(str(e))
                    break
                if not data:
                    continue
                buf.extend(data)
                if b"\n" in buf:
                    parts = bytes(buf).split(b"\n")
                    buf = bytearray(parts.pop())
                    out = []
                    for p in parts:
                        p = p.strip()
                        if p:
                            out.append(p.decode("utf-8", "ignore"))
                    if out:
                        self.lines.emit(out)
                if len(buf) > 8192:
                    buf.clear()
        finally:
            try:
                with self._wlock:
                    if self.ser:
                        self.ser.close()
            except Exception:
                pass

    def send(self, text):
        """线程安全写一行文本；返回 (ok, err)。"""
        line = ((text or "").rstrip("\r\n") + "\n").encode("utf-8")
        with self._wlock:
            ser = self.ser
            if ser is None or not ser.is_open:
                return False, "串口未打开"
            try:
                ser.write(line)
                return True, ""
            except Exception as e:
                return False, str(e)

    def stop(self):
        self._stop = True
        self.wait(400)


# ----------------------------------------------------------------------------
# 波形控件
# ----------------------------------------------------------------------------
class WaveformWidget(QWidget):
    hoverInfo = Signal(str)
    HINT_TEXT = "鼠标移入看数值 · Shift+左键设光标A · Ctrl+左键设光标B · 右键清除"

    def __init__(self, state):
        super().__init__()
        self.state = state
        self.hover_x = None
        self.y_sm = None
        self.freeze_end = None
        self.cursor_a = None      # (t, [各通道值])
        self.cursor_b = None
        self._measure_text = ""
        self._last_hover_px = None
        self.setMouseTracking(True)
        self.setMinimumHeight(220)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def reset_scale(self):
        self.y_sm = None

    # ---------- 事件 ----------
    def mouseMoveEvent(self, ev):
        pos = ev.position()
        if self._plot_rect().contains(pos):
            moved = self.hover_x is None or abs(pos.x() - self.hover_x) >= 0.5
            self.hover_x = pos.x()
            px = int(pos.x())
            if px != self._last_hover_px:
                self._last_hover_px = px
                self._emit_readout(pos.x())
            if moved:
                self.update()
        else:
            self._clear_hover()

    def leaveEvent(self, ev):
        self._clear_hover()

    def _clear_hover(self):
        changed = self.hover_x is not None
        self.hover_x = None
        self._last_hover_px = None
        if changed:
            self.update()
        self.hoverInfo.emit(self._measure_text or self.HINT_TEXT)

    def mousePressEvent(self, ev):
        r = self._plot_rect()
        pos = ev.position()
        if not r.contains(pos):
            return
        if ev.button() == Qt.RightButton:
            self.clear_cursors()
            return
        mods = ev.modifiers()
        if ev.button() == Qt.LeftButton and (mods & (Qt.ShiftModifier | Qt.ControlModifier)):
            snap = self._snapshot_at(pos.x())
            if snap is None:
                return
            if mods & Qt.ShiftModifier:
                self.cursor_a = snap
            else:
                self.cursor_b = snap
            self._update_measure()
            self.update()

    def clear_cursors(self):
        self.cursor_a = None
        self.cursor_b = None
        self._update_measure()
        self.update()

    # ---------- 工具 ----------
    MARGIN = {"l": 58, "r": 14, "t": 12, "b": 26}

    def _plot_rect(self):
        m = self.MARGIN
        return QRectF(m["l"], m["t"], max(10, self.width() - m["l"] - m["r"]),
                      max(10, self.height() - m["t"] - m["b"]))

    @staticmethod
    def _nice_step(rng, target):
        raw = rng / max(1, target)
        if raw <= 0 or not math.isfinite(raw):
            return 1.0
        p = 10.0 ** math.floor(math.log10(raw))
        n = raw / p
        m = 1 if n <= 1 else 2 if n <= 2 else 5 if n <= 5 else 10
        return m * p

    def _time_view(self):
        ring = self.state.ring
        if len(ring) < 2:
            return None
        if self.state.paused and self.freeze_end is not None:
            t_end = self.freeze_end
        else:
            t_end = ring.last_time()
        t_start = max(ring.t[0], t_end - self.state.win_sec)
        if t_end <= t_start:
            t_start = t_end - 1e-3
        return t_start, t_end

    def _visible(self):
        st = self.state
        return [c for c in range(min(len(st.names), len(st.ring.ch))) if st.visible[c]]

    def _t_to_index(self, t_query):
        ring = self.state.ring
        ts = ring.t
        k = bisect_left(ts, t_query)
        k = max(0, min(len(ts) - 1, k))
        if k > 0 and abs(ts[k - 1] - t_query) < abs(ts[k] - t_query):
            k -= 1
        return k

    def _snapshot_at(self, x):
        tv = self._time_view()
        if tv is None:
            return None
        t_start, t_end = tv
        r = self._plot_rect()
        if r.width() <= 0:
            return None
        tq = t_start + (x - r.left()) / r.width() * (t_end - t_start)
        ring = self.state.ring
        if not ring.t:
            return None
        k = self._t_to_index(tq)
        n = min(len(self.state.names), len(ring.ch))
        vals = [ring.ch[c][k] if k < len(ring.ch[c]) else float("nan") for c in range(n)]
        return (ring.t[k], vals)

    def _update_measure(self):
        a, b = self.cursor_a, self.cursor_b
        if not a or not b:
            self._measure_text = ""
            self.hoverInfo.emit(self.HINT_TEXT)
            return
        dt = abs(b[0] - a[0])
        freq = (1.0 / dt) if dt > 1e-12 else 0.0
        t_a, va = a
        t_b, vb = b
        parts = ["A=%.4fs" % t_a, "B=%.4fs" % t_b, "Δt=%.2fms" % (dt * 1000.0)]
        if freq:
            parts.append("1/Δt=%.2fHz" % freq)
        st = self.state
        for c in self._visible():
            if c < len(va) and c < len(vb) and va[c] == va[c] and vb[c] == vb[c]:
                parts.append("%s Δ=%s" % (st.names[c], fmt_num(vb[c] - va[c])))
        self._measure_text = "  ".join(parts)
        self.hoverInfo.emit(self._measure_text)

    def _emit_readout(self, x):
        st = self.state
        tv = self._time_view()
        if tv is None:
            return
        t_start, t_end = tv
        r = self._plot_rect()
        if r.width() <= 0:
            return
        frac = (x - r.left()) / r.width()
        t_query = t_start + frac * (t_end - t_start)
        ring = st.ring
        k = self._t_to_index(t_query)
        parts = ["t=%.3fs" % ring.t[k]]
        for c in self._visible():
            arr = ring.ch[c]
            v = arr[k] if k < len(arr) else float("nan")
            parts.append("%s=%s" % (st.names[c], fmt_num(v)))
        self.hoverInfo.emit("  ".join(parts))

    # ---------- 绘制 ----------
    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#151d28"))
        r = self._plot_rect()
        x0, y0, pw, ph = r.left(), r.top(), r.width(), r.height()

        # 背景渐变
        g = QLinearGradient(0, y0, 0, y0 + ph)
        g.setColorAt(0, QColor("#121a25"))
        g.setColorAt(1, QColor("#0f151e"))
        p.fillRect(r, g)

        st = self.state
        ring = st.ring
        tv = self._time_view()
        if tv is None:
            p.setPen(QColor("#8b98a9"))
            p.setFont(QFont("Microsoft YaHei UI", 10))
            p.drawText(r, Qt.AlignCenter, "等待数据…\n连接串口或开启演示模式")
            return
        t_start, t_end = tv
        t_span = max(1e-9, t_end - t_start)

        vis = self._visible()
        if not vis:
            p.setPen(QColor("#8b98a9"))
            p.drawText(r, Qt.AlignCenter, "未勾选任何通道")
            return

        ts = ring.t
        i0 = bisect_left(ts, t_start)
        i1 = bisect_right(ts, t_end)
        if i1 < i0:
            i1 = i0
        count = i1 - i0
        cols = max(1, int(pw))
        INF = float("inf")

        # ---- 1) 聚合：稠密 -> 每像素列 min/max；稀疏 -> 逐点折线 ----
        dense = count > 2 * cols
        bounds = None
        if dense:
            step = t_span / cols
            bounds = [i0]
            b = i0
            for j in range(1, cols):
                b = bisect_left(ts, t_start + j * step, b, i1)
                bounds.append(b)
            bounds.append(i1)

        dense_series = []   # (c, cmin, cmax)
        sparse_series = []  # (c, [段, 段, ...]，每段是 [(t, v), ...])
        y_min, y_max = INF, -INF

        for c in vis:
            arr = ring.ch[c]
            n_valid_len = min(i1, len(arr))
            if n_valid_len <= i0:
                continue
            nan_cnt = ring.nan[c] if c < len(ring.nan) else -1
            if nan_cnt >= (n_valid_len - i0):
                continue    # 窗口内全为 NaN
            if dense:
                cmin = [INF] * cols
                cmax = [-INF] * cols
                if nan_cnt <= 0:
                    # 常见路径：整通道无 NaN，min/max 走 C 实现，不产生逐点 Python 循环
                    for j in range(cols):
                        a = bounds[j]
                        b = bounds[j + 1]
                        if b > n_valid_len:
                            b = n_valid_len
                        if b > a:
                            sl = arr[a:b]
                            cmin[j] = min(sl)
                            cmax[j] = max(sl)
                else:
                    for j in range(cols):
                        a = bounds[j]
                        b = bounds[j + 1]
                        if b > n_valid_len:
                            b = n_valid_len
                        if b > a:
                            vals = [v for v in arr[a:b] if v == v]
                            if vals:
                                cmin[j] = min(vals)
                                cmax[j] = max(vals)
                lo = min(cmin)
                hi = max(cmax)
                if lo == INF:
                    continue
                dense_series.append((c, cmin, cmax))
            else:
                segs = []
                cur = []
                lo, hi = INF, -INF
                for i in range(i0, n_valid_len):
                    v = arr[i]
                    if v == v:
                        cur.append((ts[i], v))
                        if v < lo:
                            lo = v
                        if v > hi:
                            hi = v
                    elif cur:
                        segs.append(cur)
                        cur = []
                if cur:
                    segs.append(cur)
                if not segs:
                    continue
                sparse_series.append((c, segs))
            if lo < y_min:
                y_min = lo
            if hi > y_max:
                y_max = hi

        if not dense_series and not sparse_series:
            p.setPen(QColor("#8b98a9"))
            p.drawText(r, Qt.AlignCenter, "窗口内无有效数据")
            return

        # ---- Y 范围（平滑跟随） ----
        if not math.isfinite(y_min) or not math.isfinite(y_max):
            y_min, y_max = -1.0, 1.0
        if y_max - y_min < 1e-9:
            y_max += 0.5
            y_min -= 0.5
        pad = (y_max - y_min) * 0.08
        y_min -= pad
        y_max += pad
        if self.y_sm is not None:
            a = 0.75
            smin = self.y_sm[0] * a + y_min * (1 - a)
            smax = self.y_sm[1] * a + y_max * (1 - a)
            smin = min(smin, y_min)
            smax = max(smax, y_max)
        else:
            smin, smax = y_min, y_max
        self.y_sm = (smin, smax)
        y_min, y_max = smin, smax
        y_span = max(1e-9, y_max - y_min)

        def mx(t):
            return x0 + (t - t_start) / t_span * pw

        def my(v):
            return y0 + ph - (v - y_min) / y_span * ph

        # ---- 网格与刻度 ----
        p.setFont(QFont("Consolas", 8))
        y_step = self._nice_step(y_span, 5)
        v = math.ceil(y_min / y_step) * y_step
        while v <= y_max + 1e-9:
            y = my(v)
            col = QColor("#33465c") if abs(v) < y_step * 1e-6 else QColor("#1d2836")
            p.setPen(QPen(col, 1))
            p.drawLine(QPointF(x0, y), QPointF(x0 + pw, y))
            p.setPen(QColor("#7c8ba0"))
            lab = ("%.0f" % v) if abs(v) >= 100 else ("%.2f" % v) if abs(v) >= 1 else ("%.3f" % v)
            p.drawText(QRectF(0, y - 8, x0 - 7, 16), Qt.AlignRight | Qt.AlignVCenter, lab)
            v += y_step

        x_step = self._nice_step(t_span, 8)
        t = math.ceil(t_start / x_step) * x_step
        while t <= t_end + 1e-9:
            x = mx(t)
            p.setPen(QPen(QColor("#1d2836"), 1))
            p.drawLine(QPointF(x, y0), QPointF(x, y0 + ph))
            p.setPen(QColor("#7c8ba0"))
            lab = ("%.2f" % t if x_step < 0.1 else "%.1f" % t) + "s"
            p.drawText(QRectF(x - 30, y0 + ph + 5, 60, 16), Qt.AlignHCenter | Qt.AlignTop, lab)
            t += x_step

        # ---- 波形（每通道一次 drawPath） ----
        p.setBrush(Qt.NoBrush)
        for c, cmin, cmax in dense_series:
            col = QColor(PALETTE[c % len(PALETTE)])
            p.setPen(QPen(col, 1.4))
            path = QPainterPath()
            for j in range(cols):
                lo = cmin[j]
                if lo == INF:
                    continue
                x = x0 + j + 0.5
                path.moveTo(x, my(cmax[j]))
                path.lineTo(x, my(lo))
            p.drawPath(path)

        for c, segs in sparse_series:
            col = QColor(PALETTE[c % len(PALETTE)])
            p.setPen(QPen(col, 1.6))
            for seg in segs:
                if len(seg) == 1:
                    p.drawEllipse(QPointF(mx(seg[0][0]), my(seg[0][1])), 1.2, 1.2)
                    continue
                path = QPainterPath()
                path.moveTo(mx(seg[0][0]), my(seg[0][1]))
                for tt, vv in seg[1:]:
                    path.lineTo(mx(tt), my(vv))
                p.drawPath(path)

        # ---- 光标 A/B ----
        for tag, cur, colr in (("A", self.cursor_a, "#facc15"),
                               ("B", self.cursor_b, "#f472b6")):
            if cur is None:
                continue
            tx = mx(cur[0])
            if tx < x0 - 1 or tx > x0 + pw + 1:
                continue
            p.setPen(QPen(QColor(colr), 1, Qt.DashLine))
            p.drawLine(QPointF(tx, y0), QPointF(tx, y0 + ph))
            p.setPen(QColor(colr))
            p.setFont(QFont("Consolas", 8))
            p.drawText(QRectF(tx + 3, y0 + 1, 40, 14), Qt.AlignLeft | Qt.AlignVCenter, tag)
            p.setBrush(QColor(colr))
            p.setPen(Qt.NoPen)
            for c in vis:
                if c < len(cur[1]) and cur[1][c] == cur[1][c]:
                    p.drawEllipse(QPointF(tx, my(cur[1][c])), 2.0, 2.0)

        # ---- 悬停十字线 ----
        if self.hover_x is not None and x0 <= self.hover_x <= x0 + pw:
            frac = (self.hover_x - x0) / pw
            tq = t_start + frac * t_span
            k = self._t_to_index(tq)
            nx = mx(ts[k])
            p.setPen(QPen(QColor(148, 180, 214, 150), 1, Qt.DashLine))
            p.drawLine(QPointF(nx, y0), QPointF(nx, y0 + ph))
            for c in vis:
                arr = ring.ch[c]
                if k < len(arr):
                    val = arr[k]
                    if val == val:
                        p.setBrush(QColor(PALETTE[c % len(PALETTE)]))
                        p.setPen(Qt.NoPen)
                        p.drawEllipse(QPointF(nx, my(val)), 3, 3)


def fmt_num(x):
    if x is None or x != x or not math.isfinite(x):
        return "NaN"
    a = abs(x)
    if a >= 1000:
        return "%.1f" % x
    if a >= 100:
        return "%.2f" % x
    if a >= 1:
        return "%.3f" % x
    return "%.4f" % x


# ----------------------------------------------------------------------------
# 命令输入框（上下键历史）
# ----------------------------------------------------------------------------
class CommandEdit(QLineEdit):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._history = []
        self._pos = 0

    def remember(self, text):
        text = (text or "").strip()
        if text and (not self._history or self._history[-1] != text):
            self._history.append(text)
            if len(self._history) > 50:
                self._history = self._history[-50:]
        self._pos = len(self._history)

    def keyPressEvent(self, ev):
        key = ev.key()
        if key == Qt.Key_Up and self._history:
            if self._pos > 0:
                self._pos -= 1
            self.setText(self._history[self._pos])
            self.end(False)
            return
        if key == Qt.Key_Down and self._history:
            if self._pos < len(self._history) - 1:
                self._pos += 1
                self.setText(self._history[self._pos])
            else:
                self._pos = len(self._history)
                self.clear()
            self.end(False)
            return
        super().keyPressEvent(ev)


# ----------------------------------------------------------------------------
# 主窗口
# ----------------------------------------------------------------------------
class MainWindow(QMainWindow):
    def __init__(self, auto_demo=False):
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1280, 800)
        self.setMinimumSize(1000, 660)

        self.ring = Ring()
        self.names = list(DEFAULT_NAMES)
        self.visible = [not (("bus" in n.lower()) or (n.lower() in ("ia", "ib", "ic"))) for n in self.names]
        self.win_sec = 5.0
        self.fs = 1000.0
        self.time_base = "rate"
        self.paused = False
        self.frames = 0
        self.errors = 0
        self.fps = 0.0
        self.latest = []
        self.recording = False
        self.rec_rows = []
        self.worker = None
        self.connected = False
        self.demo = False
        self.demo_phase = 0
        self._fps_last_t = time.perf_counter()
        self._fps_last_n = 0
        self.dirty = True
        self._ch_rows = []
        self.settings = QSettings("PMSM", "PMSM_Host")
        self._saved_port = ""

        self._build_ui()
        self._apply_qss()
        self._load_settings()
        self._refresh_ports()

        # 定时器
        self.t_repaint = QTimer(self)
        self.t_repaint.timeout.connect(self._on_repaint)
        self.t_repaint.start(33)

        self.t_stats = QTimer(self)
        self.t_stats.timeout.connect(self._on_stats)
        self.t_stats.start(500)

        # 通道实时读数刷新（比统计卡片更快，读数值 8 Hz 左右）
        self.t_values = QTimer(self)
        self.t_values.timeout.connect(self._update_channel_values)
        self.t_values.start(120)

        self.t_demo = QTimer(self)
        self.t_demo.timeout.connect(self._on_demo_tick)

        self.log("PMSM 电流环上位机就绪。支持 FireWater 逗号数值帧与 name=value 命名帧；可先点「演示模式」查看波形。")
        if auto_demo:
            QTimer.singleShot(200, self.toggle_demo)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)
        v.addWidget(self._build_header())

        body = QWidget()
        h = QHBoxLayout(body)
        h.setContentsMargins(14, 12, 14, 12)
        h.setSpacing(12)
        h.addWidget(self._build_sidebar())
        h.addLayout(self._build_workspace(), 1)
        v.addWidget(body, 1)

    def _build_header(self):
        bar = QFrame()
        bar.setObjectName("header")
        bar.setFixedHeight(58)
        h = QHBoxLayout(bar)
        h.setContentsMargins(14, 6, 14, 6)
        h.setSpacing(10)

        logo = QLabel("F427")
        logo.setObjectName("logo")
        logo.setFixedSize(36, 36)
        logo.setAlignment(Qt.AlignCenter)
        h.addWidget(logo)

        tv = QVBoxLayout()
        tv.setSpacing(0)
        t1 = QLabel(APP_TITLE)
        t1.setObjectName("appTitle")
        t2 = QLabel("STM32F427 · USART2 · 文本帧 / VOFA 兼容 · 波形 + 记录 + 命令")
        t2.setObjectName("appSub")
        tv.addWidget(t1)
        tv.addWidget(t2)
        h.addLayout(tv)
        h.addStretch(1)

        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(180)
        self.port_combo.setToolTip("串口")
        h.addWidget(self.port_combo)

        btn_refresh = QPushButton("刷新")
        btn_refresh.setToolTip("刷新串口列表")
        btn_refresh.clicked.connect(self._refresh_ports)
        h.addWidget(btn_refresh)

        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "230400", "460800", "921600", "2000000"])
        self.baud_combo.setToolTip("波特率")
        h.addWidget(self.baud_combo)

        self.btn_conn = QPushButton("连接串口")
        self.btn_conn.setObjectName("primary")
        self.btn_conn.clicked.connect(self.toggle_connect)
        h.addWidget(self.btn_conn)

        self.btn_demo = QPushButton("演示模式")
        self.btn_demo.clicked.connect(self.toggle_demo)
        h.addWidget(self.btn_demo)

        self.dot = QLabel("●")
        self.dot.setStyleSheet("color:#64748b; font-size:16px;")
        h.addWidget(self.dot)
        self.conn_label = QLabel("未连接")
        self.conn_label.setObjectName("muted")
        self.conn_label.setMinimumWidth(72)
        h.addWidget(self.conn_label)
        return bar

    def _card(self, title=None):
        f = QFrame()
        f.setObjectName("card")
        lay = QVBoxLayout(f)
        lay.setContentsMargins(12, 10, 12, 12)
        lay.setSpacing(7)
        if title:
            t = QLabel(title)
            t.setObjectName("cardTitle")
            lay.addWidget(t)
        return f, lay

    def _build_sidebar(self):
        side = QWidget()
        side.setFixedWidth(276)
        v = QVBoxLayout(side)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)

        # 数据源 / 提示
        c, l = self._card("串口连接")
        hint = QLabel("USART2：PD5(TX)/PD6(RX)，USB-TTL TX/RX 交叉、共地，115200 8N1。无硬件时可点顶部「演示模式」。")
        hint.setObjectName("hint")
        hint.setWordWrap(True)
        l.addWidget(hint)
        v.addWidget(c)

        # 通道
        c, l = self._card("通道")
        cap = QLabel("通道名（按上报顺序，逗号分隔）")
        cap.setObjectName("muted")
        l.addWidget(cap)
        self.names_edit = QLineEdit(",".join(self.names))
        self.names_edit.editingFinished.connect(self.apply_names)
        l.addWidget(self.names_edit)
        self.ch_box = QVBoxLayout()
        self.ch_box.setSpacing(2)
        l.addLayout(self.ch_box)
        self._rebuild_channel_list(in_list=True)
        v.addWidget(c)

        # 显示
        c, l = self._card("显示")
        row = QHBoxLayout()
        row.setSpacing(6)
        lab = QLabel("时间窗")
        lab.setObjectName("muted")
        row.addWidget(lab)
        self.win_combo = QComboBox()
        for s in (0.2, 0.5, 1, 2, 5, 10, 20):
            self.win_combo.addItem("%g s" % s, float(s))
        self.win_combo.setCurrentIndex(4)
        self.win_combo.setToolTip("波形显示时间窗（短窗口看阶跃/纹波细节，长窗口看趋势）")
        self.win_combo.currentIndexChanged.connect(self._on_win_changed)
        row.addWidget(self.win_combo, 1)
        self.btn_pause = QPushButton("暂停")
        self.btn_pause.clicked.connect(self.toggle_pause)
        row.addWidget(self.btn_pause)
        l.addLayout(row)

        row = QHBoxLayout()
        row.setSpacing(6)
        lab = QLabel("时基")
        lab.setObjectName("muted")
        row.addWidget(lab)
        self.tb_combo = QComboBox()
        self.tb_combo.addItem("按采样率", "rate")
        self.tb_combo.addItem("按到达时间", "wall")
        self.tb_combo.currentIndexChanged.connect(self._on_tb_changed)
        row.addWidget(self.tb_combo, 1)
        self.fs_spin = QSpinBox()
        self.fs_spin.setRange(10, 50000)
        self.fs_spin.setSingleStep(10)
        self.fs_spin.setValue(1000)
        self.fs_spin.setSuffix(" Hz")
        self.fs_spin.setToolTip("采样率（按采样率时基使用）")
        self.fs_spin.valueChanged.connect(self._on_fs_changed)
        row.addWidget(self.fs_spin)
        l.addLayout(row)
        v.addWidget(c)

        # 记录
        c, l = self._card("记录")
        row = QHBoxLayout()
        row.setSpacing(6)
        self.btn_rec = QPushButton("开始记录")
        self.btn_rec.clicked.connect(self.toggle_record)
        row.addWidget(self.btn_rec)
        self.btn_clear = QPushButton("清空缓存")
        self.btn_clear.clicked.connect(self.clear_cache)
        row.addWidget(self.btn_clear)
        l.addLayout(row)
        row = QHBoxLayout()
        row.setSpacing(6)
        self.btn_export = QPushButton("导出记录")
        self.btn_export.setEnabled(False)
        self.btn_export.setToolTip("把「开始记录」采集到的数据导出为 CSV")
        self.btn_export.clicked.connect(self.export_csv)
        row.addWidget(self.btn_export)
        self.btn_export_ring = QPushButton("导出缓存")
        self.btn_export_ring.setEnabled(False)
        self.btn_export_ring.setToolTip("把当前波形缓存（最多约 13 万点/通道）导出为 CSV")
        self.btn_export_ring.clicked.connect(self.export_ring_csv)
        row.addWidget(self.btn_export_ring)
        l.addLayout(row)
        self.rec_meta = QLabel("未记录")
        self.rec_meta.setObjectName("muted")
        l.addWidget(self.rec_meta)
        v.addWidget(c)
        v.addStretch(1)
        return side

    def _build_workspace(self):
        col = QVBoxLayout()
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(10)

        # 统计
        stats = QHBoxLayout()
        stats.setSpacing(10)
        self.stat_fps = self._stat_card(stats, "帧率")
        self.stat_frames = self._stat_card(stats, "已收帧数")
        self.stat_err = self._stat_card(stats, "解析错误")
        self.stat_rec = self._stat_card(stats, "记录行数")
        col.addLayout(stats)

        # 波形
        card = QFrame()
        card.setObjectName("chartCard")
        cv = QVBoxLayout(card)
        cv.setContentsMargins(0, 0, 0, 0)
        cv.setSpacing(0)
        head = QWidget()
        hv = QHBoxLayout(head)
        hv.setContentsMargins(12, 6, 12, 6)
        hv.setSpacing(8)
        ttl = QLabel("实时波形")
        ttl.setObjectName("cardTitle")
        hv.addWidget(ttl)
        self.pill_win = QLabel("窗口 5 s")
        self.pill_win.setObjectName("pill")
        hv.addWidget(self.pill_win)
        self.pill_fs = QLabel("采样率 1000 Hz")
        self.pill_fs.setObjectName("pill")
        hv.addWidget(self.pill_fs)
        self.pill_paused = QLabel("已暂停")
        self.pill_paused.setObjectName("pill")
        self.pill_paused.setStyleSheet("color:#facc15; border-color:#5b4a16;")
        self.pill_paused.setVisible(False)
        hv.addWidget(self.pill_paused)
        hv.addStretch(1)
        self.readout = QLabel(WaveformWidget.HINT_TEXT)
        self.readout.setObjectName("readout")
        hv.addWidget(self.readout)
        cv.addWidget(head)
        self.wave = WaveformWidget(self)
        self.wave.hoverInfo.connect(self.readout.setText)
        cv.addWidget(self.wave, 1)
        col.addWidget(card, 1)

        # 命令
        card = QFrame()
        card.setObjectName("cmdCard")
        cv = QVBoxLayout(card)
        cv.setContentsMargins(12, 8, 12, 10)
        cv.setSpacing(7)
        row = QHBoxLayout()
        row.setSpacing(6)
        self.cmd_edit = CommandEdit()
        self.cmd_edit.setPlaceholderText("下发命令，回车发送，例如：SET Kp 0.35 / PING / START")
        self.cmd_edit.returnPressed.connect(self._send_from_edit)
        row.addWidget(self.cmd_edit, 1)
        b = QPushButton("发送")
        b.setObjectName("primary")
        b.clicked.connect(self._send_from_edit)
        row.addWidget(b)
        for txt in ("PING", "START", "STOP"):
            b = QPushButton(txt)
            b.clicked.connect(lambda checked=False, t=txt: self.send_command(t))
            row.addWidget(b)
        cv.addLayout(row)
        self.log_box = QPlainTextEdit()
        self.log_box.setObjectName("log")
        self.log_box.setReadOnly(True)
        self.log_box.document().setMaximumBlockCount(400)
        self.log_box.setFixedHeight(86)
        cv.addWidget(self.log_box)
        col.addWidget(card)
        return col

    def _stat_card(self, parent_layout, key):
        f = QFrame()
        f.setObjectName("statCard")
        l = QVBoxLayout(f)
        l.setContentsMargins(12, 6, 12, 8)
        l.setSpacing(0)
        k = QLabel(key)
        k.setObjectName("statKey")
        v = QLabel("0")
        v.setObjectName("statVal")
        l.addWidget(k)
        l.addWidget(v)
        parent_layout.addWidget(f, 1)
        return v

    def _apply_qss(self):
        self.setStyleSheet(QSS)

    # ------------------------------------------------------------------ 端口
    def _refresh_ports(self):
        cur = self.port_combo.currentData() or self._saved_port
        self.port_combo.clear()
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            self.port_combo.addItem("未发现串口", None)
            return
        for p in ports:
            desc = p.description if p.description and p.description != "n/a" else ""
            label = "%s — %s" % (p.device, desc) if desc else p.device
            self.port_combo.addItem(label, p.device)
        if cur:
            i = self.port_combo.findData(cur)
            if i >= 0:
                self.port_combo.setCurrentIndex(i)

    # ------------------------------------------------------------------ 通道
    def apply_names(self):
        old = self.names
        new = parse_names(self.names_edit.text())
        self.names = new
        self.visible = [self.visible[i] if i < len(old) and i < len(self.visible)
                        else (not (("bus" in n.lower()) or (n.lower() in ("ia", "ib", "ic"))))
                        for i, n in enumerate(new)]
        self._rebuild_channel_list()
        self.dirty = True

    def _rebuild_channel_list(self, in_list=False):
        if in_list:
            self._ch_rows = []
            # 清空布局（首次）
        while self.ch_box.count():
            item = self.ch_box.takeAt(0)
            w = item.widget()
            if w:
                w.deleteLater()
        self._ch_rows = []
        for i, nm in enumerate(self.names):
            row = QWidget()
            h = QHBoxLayout(row)
            h.setContentsMargins(2, 1, 2, 1)
            h.setSpacing(6)
            cb = QCheckBox()
            cb.setChecked(bool(self.visible[i]))
            cb.toggled.connect(lambda checked, idx=i: self._on_ch_toggle(idx, checked))
            sw = QLabel()
            sw.setFixedSize(10, 10)
            sw.setStyleSheet("background:%s; border-radius:2px;" % PALETTE[i % len(PALETTE)])
            name = QLabel(nm)
            name.setObjectName("chName")
            name.setStyleSheet("color:#e6edf3;" if self.visible[i] else "color:#64748b;")
            val = QLabel("—")
            val.setObjectName("chVal")
            val.setFixedWidth(64)
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            h.addWidget(cb)
            h.addWidget(sw)
            h.addWidget(name, 1)
            h.addWidget(val)
            self.ch_box.addWidget(row)
            self._ch_rows.append((cb, row, name, val))
        self._update_channel_values()

    def _on_ch_toggle(self, idx, checked):
        if idx < len(self.visible):
            self.visible[idx] = checked
            if idx < len(self._ch_rows):
                self._ch_rows[idx][2].setStyleSheet("color:#e6edf3;" if checked else "color:#64748b;")
            self.dirty = True

    def _update_channel_values(self):
        for i, (cb, row, name, val) in enumerate(self._ch_rows):
            x = self.latest[i] if i < len(self.latest) else None
            txt = fmt_num(x) if x is not None else "—"
            if val.text() != txt:
                val.setText(txt)

    # ------------------------------------------------------------------ 数据入口
    def push_frame(self, vals, t_override=None):
        if not vals:
            return
        if t_override is not None:
            t = t_override
        elif self.time_base == "rate":
            t = self.ring.frames / max(1.0, float(self.fs))
        else:
            t = time.perf_counter() - self._t0

        if len(vals) > len(self.names):
            before = len(self.names)
            for i in range(before, len(vals)):
                self.names.append("ch%d" % (i + 1))
                self.visible.append(True)
            self.names_edit.setText(",".join(self.names))
            self._rebuild_channel_list()

        self.latest = vals
        self.ring.push(t, vals)
        self.frames += 1
        if self.recording:
            if len(self.rec_rows) < MAX_REC:
                self.rec_rows.append((t, tuple(vals[:len(self.names)])))
            elif len(self.rec_rows) == MAX_REC:
                self.log("记录已达上限 %d 行，自动停止记录" % MAX_REC, "er")
                self.toggle_record()
        self.dirty = True

    def handle_line(self, line):
        r = parse_line(line)
        if r is None:
            return
        if r == "error":
            self.errors += 1
            return
        kind, payload = r
        if kind == "vals":
            self.push_frame(payload)
        else:
            # 命名帧
            idx = {n: i for i, n in enumerate(self.names)}
            changed = False
            for k in payload:
                if k not in idx:
                    idx[k] = len(self.names)
                    self.names.append(k)
                    self.visible.append(not (("bus" in k.lower()) or (k.lower() in ("ia", "ib", "ic"))))
                    changed = True
            if changed:
                self.names_edit.setText(",".join(self.names))
                self._rebuild_channel_list()
            n = max(idx[k] for k in payload) + 1
            vals = [float("nan")] * n
            for k, v in payload.items():
                vals[idx[k]] = v
            self.push_frame(vals)

    # ------------------------------------------------------------------ 串口
    def toggle_connect(self):
        if self.connected:
            self.disconnect_serial()
            return
        port = self.port_combo.currentData()
        if not port:
            self.log("没有可用串口，请插入 USB-TTL 后点「刷新」", "er")
            return
        if self.demo:
            self.toggle_demo()
        baud = int(self.baud_combo.currentText())
        self._saved_port = str(port)
        self.worker = SerialWorker(port, baud)
        self.worker.lines.connect(self._on_serial_lines)
        self.worker.error.connect(self._on_serial_error)
        self.worker.start()
        self.connected = True
        self._t0 = time.perf_counter()
        self.btn_conn.setText("断开")
        self._set_status("串口已连接", "on")
        self.port_combo.setEnabled(False)
        self.baud_combo.setEnabled(False)
        self.log("串口 %s 已打开，波特率 %d，等待数据…" % (port, baud))

    def _on_serial_lines(self, lines):
        for ln in lines:
            self.handle_line(ln)

    def _on_serial_error(self, msg):
        self.log("串口错误：%s" % msg, "er")
        self.disconnect_serial()

    def disconnect_serial(self):
        if self.worker:
            self.worker.stop()
            self.worker = None
        self.connected = False
        self.btn_conn.setText("连接串口")
        self._set_status("未连接", "")
        self.port_combo.setEnabled(True)
        self.baud_combo.setEnabled(True)
        if not self.demo:
            self.log("串口已断开")

    def _set_status(self, text, cls):
        self.conn_label.setText(text)
        color = {"on": "#4ade80", "demo": "#facc15"}.get(cls, "#64748b")
        self.dot.setStyleSheet("color:%s; font-size:16px;" % color)

    # ------------------------------------------------------------------ 演示
    def toggle_demo(self):
        if self.demo:
            self.demo = False
            self.t_demo.stop()
            self.btn_demo.setText("演示模式")
            self.btn_demo.setObjectName("")
            self.btn_demo.style().unpolish(self.btn_demo)
            self.btn_demo.style().polish(self.btn_demo)
            self._set_status("未连接", "")
            self.log("演示模式已停止")
            return
        if self.connected:
            self.disconnect_serial()
        self.demo = True
        self.ring.reset()
        self.frames = 0
        self.errors = 0
        self.rec_rows = []
        self.btn_export.setEnabled(False)
        self.btn_export_ring.setEnabled(False)
        self.names = list(DEFAULT_NAMES)
        self.visible = [not (("bus" in n.lower()) or (n.lower() in ("ia", "ib", "ic"))) for n in self.names]
        self.names_edit.setText(",".join(self.names))
        self._rebuild_channel_list()
        self.wave.reset_scale()
        self.wave.clear_cursors()
        self.demo_phase = 0
        self._demo_t = 0.0
        self._demo_acc = 0.0
        self._demo_last = time.perf_counter()
        # 2 阶欠阻尼状态（wN=2π·55, ζ=0.55）
        self._wN = 2 * math.pi * 55.0
        self._zeta = 0.55
        self._dx = 0.0
        self._dv = 0.0
        self.btn_demo.setText("停止演示")
        self.btn_demo.setObjectName("demoOn")
        self.btn_demo.style().unpolish(self.btn_demo)
        self.btn_demo.style().polish(self.btn_demo)
        self._set_status("演示模式", "demo")
        self.t_demo.start(10)
        self.log("演示模式已启动：内置 2 阶欠阻尼响应（iq 2 A 阶跃，4 s 周期）")

    def _on_demo_tick(self):
        if not self.demo:
            return
        now = time.perf_counter()
        self._demo_acc += now - self._demo_last
        self._demo_last = now
        if self._demo_acc > 0.2:
            self._demo_acc = 0.2
        dt = 0.001
        wN, zeta = self._wN, self._zeta
        k = 0
        while self._demo_acc >= dt and k < 220:
            self._demo_acc -= dt
            t = self._demo_t
            phase = t % 4.0
            ref = 2.0 if (1.0 <= phase < 3.0) else 0.0
            a = wN * wN * (ref - self._dx) - 2 * zeta * wN * self._dv
            self._dv += a * dt
            self._dx += self._dv * dt
            theta = 2 * math.pi * 50 * t
            ripple = 0.04 * math.sin(2 * math.pi * 300 * t)
            idv = 0.12 * math.sin(2 * math.pi * 40 * t) + 0.02 * math.sin(2 * math.pi * 180 * t)
            amp = self._dx
            ia = amp * math.cos(theta) + ripple + (self._rnd() - 0.5) * 0.02
            ib = amp * math.cos(theta - 2 * math.pi / 3) + ripple + (self._rnd() - 0.5) * 0.02
            vbus = 24 + 0.15 * math.sin(2 * math.pi * 0.2 * t)
            self.push_frame([ref, self._dx, idv, ia, ib, vbus], t)
            self._demo_t += dt
            k += 1

    def _rnd(self):
        # 轻量伪随机，避免依赖 random 状态
        self.demo_phase = (self.demo_phase * 1103515245 + 12345) & 0x7FFFFFFF
        return self.demo_phase / 0x7FFFFFFF

    # ------------------------------------------------------------------ 记录
    def toggle_record(self):
        if self.recording:
            self.recording = False
            self.btn_rec.setText("开始记录")
            self.btn_rec.setObjectName("")
            self.btn_rec.style().unpolish(self.btn_rec)
            self.btn_rec.style().polish(self.btn_rec)
            self.btn_export.setEnabled(len(self.rec_rows) > 0)
            self._update_rec_meta()
        else:
            self.recording = True
            self.rec_rows = []
            self.btn_rec.setText("停止记录")
            self.btn_rec.setObjectName("danger")
            self.btn_rec.style().unpolish(self.btn_rec)
            self.btn_rec.style().polish(self.btn_rec)
            self.btn_export.setEnabled(False)
            self.log("开始记录…")
            self._update_rec_meta()

    def _update_rec_meta(self):
        n = len(self.rec_rows)
        if self.recording:
            kb = n * (len(self.names) + 1) * 4 / 1024.0
            self.rec_meta.setText("记录中 · %d 行 / 约 %.0f KB" % (n, kb))
        elif n:
            kb = n * (len(self.names) + 1) * 4 / 1024.0
            self.rec_meta.setText("已停 · %d 行 / 约 %.0f KB" % (n, kb))
        else:
            self.rec_meta.setText("未记录")

    def clear_cache(self):
        self.ring.reset()
        self.frames = 0
        self.errors = 0
        self.latest = []
        self.rec_rows = []
        self.recording = False
        self.btn_rec.setText("开始记录")
        self.btn_rec.setObjectName("")
        self.btn_rec.style().unpolish(self.btn_rec)
        self.btn_rec.style().polish(self.btn_rec)
        self.btn_export.setEnabled(False)
        self.btn_export_ring.setEnabled(False)
        self.wave.reset_scale()
        self.wave.clear_cursors()
        self.dirty = True
        self.log("缓存已清空")

    def export_csv(self):
        if not self.rec_rows:
            return
        default = time.strftime("pmsm_log_%Y%m%d_%H%M%S.csv")
        path, _ = QFileDialog.getSaveFileName(self, "导出 CSV", default, "CSV 文件 (*.csv)")
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow(["time_s"] + self.names)
                for t, vals in self.rec_rows:
                    row = [("%.6f" % t)]
                    for i in range(len(self.names)):
                        v = vals[i] if i < len(vals) else None
                        row.append(("%g" % v) if (v is not None and v == v) else "")
                    w.writerow(row)
            self.log("已导出 %d 行 CSV：%s" % (len(self.rec_rows), path))
        except Exception as e:
            QMessageBox.warning(self, "导出失败", str(e))
            self.log("导出失败：%s" % e, "er")

    def export_ring_csv(self):
        """不经记录，直接把当前环形缓存导出（适合抓阶跃/扫频瞬间）。"""
        ring = self.ring
        if not len(ring):
            return
        default = time.strftime("pmsm_wave_%Y%m%d_%H%M%S.csv")
        path, _ = QFileDialog.getSaveFileName(self, "导出缓存 CSV", default, "CSV 文件 (*.csv)")
        if not path:
            return
        nch = min(len(self.names), len(ring.ch))
        try:
            rows = 0
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow(["time_s"] + list(self.names[:nch]))
                for i, t in enumerate(ring.t):
                    row = ["%.6f" % t]
                    for c in range(nch):
                        a = ring.ch[c]
                        v = a[i] if i < len(a) else None
                        row.append(("%g" % v) if (v is not None and v == v) else "")
                    w.writerow(row)
                    rows += 1
            self.log("已导出缓存 %d 行 CSV：%s" % (rows, path))
        except Exception as e:
            QMessageBox.warning(self, "导出失败", str(e))
            self.log("导出失败：%s" % e, "er")

    # ------------------------------------------------------------------ 命令 / 日志
    def _send_from_edit(self):
        txt = self.cmd_edit.text().strip()
        self.cmd_edit.clear()
        if txt:
            self.cmd_edit.remember(txt)
            self.send_command(txt)

    def send_command(self, text):
        text = (text or "").strip()
        if not text:
            return
        self.log("TX ▸ " + text, "tx")
        if not self.connected or self.worker is None:
            self.log("（未连接串口，命令未发出）", "er")
            return
        ok, err = self.worker.send(text)
        if not ok:
            self.log("发送失败：%s" % err, "er")

    def log(self, msg, cls=None):
        ts = time.strftime("%H:%M:%S") + ".%03d" % (int((time.time() % 1) * 1000))
        colors = {"tx": "#7dd3fc", "rx": "#86efac", "er": "#fca5a5"}
        color = colors.get(cls, "#9fb0c3")
        self.log_box.appendHtml('<span style="color:%s;">[%s] %s</span>' % (color, ts, _esc(msg)))
        sb = self.log_box.verticalScrollBar()
        sb.setValue(sb.maximum())

    # ------------------------------------------------------------------ 定时
    def _on_repaint(self):
        if self.dirty and not self.paused:
            self.wave.update()
            self.dirty = False

    def _on_stats(self):
        now = time.perf_counter()
        dt = now - self._fps_last_t
        if dt > 0:
            self.fps = (self.frames - self._fps_last_n) / dt
        self._fps_last_t = now
        self._fps_last_n = self.frames
        self.stat_fps.setText("%.0f Hz" % self.fps)
        self.stat_frames.setText("{:,}".format(self.frames))
        self.stat_err.setText(str(self.errors))
        self.stat_rec.setText("{:,}".format(len(self.rec_rows)))
        self._update_rec_meta()
        self.btn_export_ring.setEnabled(len(self.ring) > 0)

    # ------------------------------------------------------------------ 设置
    def _load_settings(self):
        s = self.settings
        try:
            geo = s.value("geometry")
            if geo is not None:
                self.restoreGeometry(geo)
        except Exception:
            pass
        try:
            self._saved_port = str(s.value("port", "") or "")
        except Exception:
            self._saved_port = ""
        try:
            idx = self.win_combo.findData(float(s.value("win_sec", 5.0)))
            if idx >= 0:
                self.win_combo.setCurrentIndex(idx)
        except Exception:
            pass
        tb = s.value("time_base")
        if tb in ("rate", "wall"):
            i = self.tb_combo.findData(tb)
            if i >= 0:
                self.tb_combo.setCurrentIndex(i)
        try:
            fs = int(float(s.value("fs", 1000)))
            if self.fs_spin.minimum() <= fs <= self.fs_spin.maximum():
                self.fs_spin.setValue(fs)
        except Exception:
            pass
        baud = str(s.value("baud", "") or "")
        if baud:
            i = self.baud_combo.findText(baud)
            if i >= 0:
                self.baud_combo.setCurrentIndex(i)

    def _save_settings(self):
        try:
            s = self.settings
            s.setValue("geometry", self.saveGeometry())
            s.setValue("win_sec", self.win_sec)
            s.setValue("time_base", self.time_base)
            s.setValue("fs", int(self.fs))
            s.setValue("baud", self.baud_combo.currentText())
            port = self.port_combo.currentData() or self._saved_port
            if port:
                s.setValue("port", str(port))
            s.sync()
        except Exception:
            pass

    def _on_win_changed(self, idx):
        self.win_sec = float(self.win_combo.itemData(idx))
        self.pill_win.setText("窗口 %g s" % self.win_sec)
        self.wave.reset_scale()
        self.dirty = True

    def _on_tb_changed(self, idx):
        self.time_base = self.tb_combo.itemData(idx)
        if self.time_base == "wall":
            self._t0 = time.perf_counter()

    def _on_fs_changed(self, val):
        self.fs = float(val)
        self.pill_fs.setText("采样率 %d Hz" % val)

    def toggle_pause(self):
        self.paused = not self.paused
        self.btn_pause.setText("继续" if self.paused else "暂停")
        self.pill_paused.setVisible(self.paused)
        if self.paused:
            self.wave.freeze_end = self.ring.last_time() if len(self.ring) else 0.0
        else:
            self.wave.freeze_end = None
            self.dirty = True
        self.wave.update()

    # ------------------------------------------------------------------ 关闭
    def closeEvent(self, ev):
        self._save_settings()
        if self.demo:
            self.t_demo.stop()
        if self.worker:
            self.worker.stop()
        ev.accept()


def _esc(s):
    return (s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


def main():
    app = QApplication(sys.argv)
    app.setApplicationName(APP_TITLE)
    win = MainWindow(auto_demo=("--demo" in sys.argv))
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

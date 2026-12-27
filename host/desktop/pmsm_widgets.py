# -*- coding: utf-8 -*-
"""
pmsm_widgets.py — 自定义绘图控件（纯 QPainter，不依赖 matplotlib / pyqtgraph）

- WaveformWidget：多通道波形、十字虚线与横纵轴数值标签、Simulink 式可拖拽游标 A/B、
  分区滚轮缩放（X轴只调X / Y轴只调Y / 图内以鼠标为中心双向缩放）、左键二维拖动波形、
  双击复位、阶跃指标标注叠加
- BodeWidget：幅频/相频双子图（对数频率轴）、PM/GM/带宽标注、解析曲线与参考曲线叠加、十字线读数
"""
import math
from bisect import bisect_left, bisect_right

from PySide6.QtCore import Qt, QPointF, QRectF, Signal
from PySide6.QtGui import (QPainter, QColor, QPen, QFont, QLinearGradient,
                           QPainterPath, QBrush, QCursor)
from PySide6.QtWidgets import QWidget, QSizePolicy

from pmsm_analysis import PALETTE, fmt_num

MONO_FONT = "Consolas"
CN_FONT = "Microsoft YaHei UI"
MIN_VIEW_SPAN = 0.0005     # 最小显示时间窗 0.5 ms，适配快速电流环微秒级上升沿观察
MAX_VIEW_SPAN = 600.0       # 最大显示时间窗 10 分钟，覆盖 5 分钟以上历史缓存全览


def _nice_step(rng, target):
    raw = rng / max(1.0, target)
    if raw <= 0 or not math.isfinite(raw):
        return 1.0
    p = 10.0 ** math.floor(math.log10(raw))
    n = raw / p
    m = 1 if n <= 1 else 2 if n <= 2 else 5 if n <= 5 else 10
    return m * p


def _fmt_axis_val(v, step):
    if abs(step) >= 100:
        return "%.0f" % v
    if abs(step) >= 1:
        return "%.2f" % v if abs(v) < 100 else "%.1f" % v
    if abs(step) >= 0.01:
        return "%.3f" % v
    return "%.4f" % v


def _strip_zeros(s):
    """去掉小数末尾无意义的 0（如 -0.00220 -> -0.0022，0.00000 -> 0）。"""
    if "." in s:
        s = s.rstrip("0").rstrip(".")
    return s if s not in ("-0", "") else "0"


def _fmt_time(v, span):
    if abs(v) < max(1e-12, span * 1e-6):
        v = 0.0
    if span < 0.05:
        return _strip_zeros("%.5f" % v) + "s"
    if span < 0.5:
        return _strip_zeros("%.4f" % v) + "s"
    if span < 5:
        return _strip_zeros("%.3f" % v) + "s"
    return _strip_zeros("%.2f" % v) + "s"


def _fmt_x_tick(u, step):
    """相对/绝对时间轴刻度文本；u 为显示坐标（相对模式即相对零点的秒偏移）。"""
    if abs(u) < step * 1e-6:
        u = 0.0
    if step < 0.001:
        s = "%.5fs" % u
    elif step < 0.01:
        s = "%.4fs" % u
    elif step < 0.1:
        s = "%.3fs" % u
    elif step < 1:
        s = "%.2fs" % u
    elif step < 10:
        s = "%.1fs" % u
    else:
        s = "%.0fs" % u
    return s


def _draw_box_text(p, x_left, y_center, text, bg=QColor("#0b1017"), fg=QColor("#e6edf3"),
                   font_pt=8, border=QColor("#2a394d")):
    """画一个紧凑的实心标签框，返回实际 QRectF 便于外部调整位置。"""
    p.setFont(QFont(MONO_FONT, font_pt, QFont.Bold))
    fm = p.fontMetrics()
    w = fm.horizontalAdvance(text) + 10
    h = fm.height() + 4
    r = QRectF(x_left, y_center - h / 2.0, w, h)
    p.setPen(QPen(border, 1))
    p.setBrush(QBrush(bg))
    p.drawRoundedRect(r, 3, 3)
    p.setPen(fg)
    p.drawText(r, Qt.AlignCenter, text)
    return r


# ============================================================================
# 波形控件
# ============================================================================
class WaveformWidget(QWidget):
    hoverInfo = Signal(str)
    measureInfo = Signal(str)
    viewChanged = Signal()

    HINT_TEXT = "滚轮缩放 · 拖动紫0线/0刻度横移波形(不暂停,0=最新时刻) · 双击复位"

    def __init__(self, state, parent=None):
        super().__init__(parent)
        self.state = state
        self.view_span = 5.0
        self.default_span = 5.0
        self.follow_live = True
        self.view_end_fixed = 0.0
        self.view_end_offset = 0.0   # 实时跟随下滚轮锚点缩放产生的右边界相对偏移（通常为 0）
        self.paused = False
        self.relative_time = True     # VOFA+ 式零点相对时间轴：0 为参考零点，负数为过去
        self.zero_t = None            # STOP/定格时锚定的内部零点时间戳
        self.stop_on_pan = True       # False 时（如阶跃分析图）平移只改本地视窗，绝不置 paused
        self._zero_drag_active = False
        self._zero_hover = False
        self._zero_drag_start_x = 0.0
        self._zero_drag_start_voff = 0.0
        self._zero_drag_start_vfix = 0.0
        self.y_mag = 1.0
        self.y_sm = None
        self.y_fixed = None          # 手动设定的 Y 显示窗口 (ymin, ymax)；None 为自动缩放
        self._y_view = None          # 最近一次绘制实际使用的 (ymin, ymax)
        self._y_auto_span = None     # 自动 Y 参考跨度（用于限制纵向缩放范围）

        self.crosshair_enabled = True
        self.only_channel = None       # 若不为 None，只画该通道（用于阶跃分析专图）
        self.extra_channel = None      # 额外叠加的参考通道索引（如 iq_ref）
        self.cursor_mode = False        # 开启后单击波形放置游标；关闭时左键拖动为平移
        self.cursor_a_t = None          # 游标时间（秒）
        self.cursor_b_t = None
        self._drag_cursor = None        # 'A' / 'B' / None
        self._cursor_hover = None       # 鼠标悬停在哪条游标线上
        self._active_cursor = "A"
        self._pan_active = False
        self._pan_mode = "xy"       # 'x'（X轴上）/ 'y'（Y轴上）/ 'xy'（绘图区内二维拖动）
        self._pan_start_x = 0.0
        self._pan_start_y = 0.0
        self._pan_start_end = 0.0
        self._pan_start_ywin = None

        self.hover_pos = None           # QPointF 鼠标位置
        self.step_overlay = None        # compute_step_metrics 的结果 dict
        self.show_band = True
        self._measure_text = ""

        self.setMouseTracking(True)
        self.setMinimumHeight(200)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        # 不挂 ToolTip，避免鼠标悬停时弹出大块说明框遮挡波形

    # ------------------------------------------------------------------ 工具
    MARGIN = {"l": 64, "r": 16, "t": 14, "b": 30}

    def _plot_rect(self):
        m = self.MARGIN
        return QRectF(m["l"], m["t"], max(10.0, self.width() - m["l"] - m["r"]),
                      max(10.0, self.height() - m["t"] - m["b"]))

    def set_paused(self, flag):
        flag = bool(flag)
        last = self.state.ring.last_time() if len(self.state.ring) else 0.0
        if flag and not self.paused:
            end_now = self.current_view_end()   # 先取当前实时右边界，再置 paused 标志，避免被旧 view_end_fixed 覆盖
            self.paused = True
            self.view_end_fixed = end_now
            self.follow_live = False
            self.view_end_offset = 0.0
            self.zero_t = last                  # 零点锚定在 STOP 时刻的最新数据时刻
        elif not flag and self.paused:
            self.paused = False
            self.follow_live = True
            self.view_end_fixed = last
            self.view_end_offset = 0.0
            self.zero_t = last
        else:
            self.paused = flag
        self.viewChanged.emit()
        self.update()

    def current_view_end(self):
        last = self.state.ring.last_time() if len(self.state.ring) else 0.0
        if self.paused or not self.follow_live:
            return self.view_end_fixed
        return last + self.view_end_offset

    def _zero_time(self):
        """显示坐标 0 对应的内部时间戳：实时跟随恒为最新采样时刻 last（数据永不越过 0 到未来），STOP/回看为冻结零点。"""
        if not self.relative_time:
            return 0.0
        if (self.paused or not self.follow_live) and self.zero_t is not None:
            return self.zero_t
        return self.state.ring.last_time() if len(self.state.ring) else 0.0

    def set_follow_latest(self):
        self.paused = False
        self.follow_live = True
        self.view_end_fixed = self.state.ring.last_time() if len(self.state.ring) else 0.0
        self.view_end_offset = 0.0
        self.zero_t = self.view_end_fixed
        self.viewChanged.emit()
        self.update()

    def reset_scale(self):
        self.y_sm = None
        self.y_mag = 1.0
        self.y_fixed = None
        self._y_view = None
        self.update()

    def reset_view(self, span=None):
        self.view_span = float(span if span is not None else self.default_span)
        self.y_mag = 1.0
        self.y_sm = None
        self.y_fixed = None
        self._y_view = None
        self.step_overlay = None
        self.set_follow_latest()

    def set_view_span(self, span):
        self.view_span = max(MIN_VIEW_SPAN, min(MAX_VIEW_SPAN, float(span)))
        self.viewChanged.emit()
        self.update()

    def set_view_window(self, t_center_or_end, span):
        self.view_span = max(MIN_VIEW_SPAN, min(MAX_VIEW_SPAN, float(span)))
        self.view_end_fixed = float(t_center_or_end)
        self.follow_live = False
        self.paused = True
        self.viewChanged.emit()
        self.update()

    def visible_span_limits(self):
        """返回历史回滚范围 (t_min_view_end, t_max_view_end)，供底部滚动条映射。"""
        ring = self.state.ring
        if not len(ring):
            return 0.0, 1.0
        t_lo = ring.t[0] + min(self.view_span * 0.5, max(0.0, ring.last_time() - ring.t[0]))
        t_hi = ring.last_time()
        if t_hi <= t_lo:
            t_hi = t_lo + 1e-3
        return t_lo, t_hi

    def _data_span_in_view(self, t_start, t_end):
        ring = self.state.ring
        lo = max(t_start, ring.t[0])
        hi = min(t_end, ring.last_time())
        if hi <= lo:
            lo, hi = ring.t[0], ring.last_time()
        if hi <= lo:
            lo, hi = t_start, t_end
        return lo, hi

    def place_cursor(self, which):
        tv = self._time_view()
        if tv is None:
            return
        lo, hi = self._data_span_in_view(*tv)
        t_new = lo + 0.5 * (hi - lo)
        if which == "A":
            self.cursor_a_t = t_new
        else:
            self.cursor_b_t = t_new
        self._active_cursor = which
        self._emit_measure()
        self.update()

    def place_both_cursors(self):
        tv = self._time_view()
        if tv is None:
            return
        lo, hi = self._data_span_in_view(*tv)
        self.cursor_a_t = lo + 0.30 * (hi - lo)
        self.cursor_b_t = lo + 0.70 * (hi - lo)
        self._emit_measure()
        self.update()

    def clear_cursors(self):
        self.cursor_a_t = None
        self.cursor_b_t = None
        self._measure_text = ""
        self.measureInfo.emit("")
        self.update()

    def clear_step_overlay(self):
        self.step_overlay = None
        self.update()

    # ------------------------------------------------------------------ 时间/取值
    def _time_view(self):
        ring = self.state.ring
        if len(ring) < 2:
            return None
        t_end = self.current_view_end()
        t_start = t_end - self.view_span
        if t_end <= t_start:
            t_start = t_end - 1e-3
        return t_start, t_end

    def _visible(self):
        st = self.state
        nmax = min(len(st.names), len(st.ring.ch))
        if self.only_channel is not None:
            out = []
            if 0 <= self.only_channel < nmax:
                out.append(self.only_channel)
            if self.extra_channel is not None and 0 <= self.extra_channel < nmax:
                if self.extra_channel not in out:
                    out.append(self.extra_channel)
            return out
        return [c for c in range(nmax)
                if c < len(st.visible) and st.visible[c]]

    def _t_to_index(self, t_query):
        ring = self.state.ring
        ts = ring.t
        k = bisect_left(ts, t_query)
        k = max(0, min(len(ts) - 1, k))
        if k > 0 and abs(ts[k - 1] - t_query) < abs(ts[k] - t_query):
            k -= 1
        return k

    def _values_at_index(self, k):
        ring = self.state.ring
        n = min(len(self.state.names), len(ring.ch))
        return [ring.ch[c][k] if k < len(ring.ch[c]) else float("nan") for c in range(n)]

    def _snapshot_at_x(self, x):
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
        return (ring.t[k], self._values_at_index(k), k)

    # ------------------------------------------------------------------ 鼠标事件
    def _cursor_screen_x(self, t, r):
        t_start, t_end = self._time_view()
        return r.left() + (t - t_start) / max(1e-12, t_end - t_start) * r.width()

    def _hit_cursor(self, pos):
        r = self._plot_rect()
        tv = self._time_view()
        if tv is None:
            return None
        best = None
        best_d = 9.0
        for tag, ct in (("A", self.cursor_a_t), ("B", self.cursor_b_t)):
            if ct is None:
                continue
            cx = self._cursor_screen_x(ct, r)
            # 顶部把手区域宽一些，线上 ±7px 内均可抓取
            near_line = (abs(pos.x() - cx) <= 7.0 and r.top() - 4 <= pos.y() <= r.bottom() + 2)
            near_handle = (r.top() - 4 <= pos.y() <= r.top() + 24 and abs(pos.x() - cx) <= 20.0)
            if (near_line or near_handle) and abs(pos.x() - cx) < best_d + (12 if near_handle else 0):
                best = tag
                best_d = abs(pos.x() - cx)
        return best

    def _zero_screen_x(self):
        r = self._plot_rect()
        tv = self._time_view()
        if tv is None or not self.relative_time:
            return None
        t_start, t_end = tv
        return r.left() + (self._zero_time() - t_start) / max(1e-12, t_end - t_start) * r.width()

    def _hit_zero_line(self, pos):
        """命中紫色零参考线（图内 ±6 px）或底部紫色短标/0 刻度数字（±14 px）。"""
        xz = self._zero_screen_x()
        if xz is None:
            return False
        r = self._plot_rect()
        if r.top() - 4 <= pos.y() <= r.bottom() + 2 and abs(pos.x() - xz) <= 6.0:
            return True
        if r.bottom() < pos.y() <= r.bottom() + 28 and abs(pos.x() - xz) <= 14.0:
            return True
        return False

    def _zone_at(self, pos):
        """按鼠标像素位置划分交互区：底部 X 轴带 / 左侧 Y 轴带 / 绘图区内部。"""
        r = self._plot_rect()
        if pos.y() > r.bottom():
            return "x"
        if pos.x() < r.left() and pos.y() >= 0:
            return "y"
        if r.contains(pos):
            return "plot"
        return None

    def _current_y_window(self):
        if (self._y_view is not None and self._y_view[1] > self._y_view[0]
                and math.isfinite(self._y_view[0]) and math.isfinite(self._y_view[1])):
            return self._y_view
        if self.y_sm is not None and self.y_sm[1] > self.y_sm[0]:
            return self.y_sm
        return (-1.0, 1.0)

    def _set_y_window(self, ymin, ymax):
        self.y_fixed = (float(ymin), float(ymax))
        self._y_view = self.y_fixed
        base_span = self._y_auto_span
        if base_span is None or base_span <= 0:
            base_span = (self.y_sm[1] - self.y_sm[0]) if self.y_sm else (ymax - ymin)
        self.y_mag = max(0.05, min(50.0, base_span / max(1e-12, self.y_fixed[1] - self.y_fixed[0])))

    def _zoom_x_at(self, frac, factor):
        """factor < 1 放大（时间窗变窄）；frac 为缩放锚点在绘图宽度中的比例（0~1）。
        只改变视图跨度与位置，绝不修改 paused / follow_live（STOP 只能由用户显式恢复）。"""
        tv = self._time_view()
        if tv is None:
            return
        t_start, t_end = tv
        span_old = max(1e-9, t_end - t_start)
        frac = max(0.0, min(1.0, float(frac)))
        new_span = max(MIN_VIEW_SPAN, min(MAX_VIEW_SPAN, self.view_span * factor))
        t_anchor = t_start + frac * span_old
        new_end = t_anchor + (1.0 - frac) * new_span
        self.view_span = new_span
        self.view_end_fixed = new_end
        if self.follow_live and not self.paused:
            last = self.state.ring.last_time()
            self.view_end_offset = new_end - last   # 保持鼠标时间锚点不动，同时不解除实时采集

    def _zoom_y_at(self, frac_from_bottom, factor):
        """factor < 1 放大（Y 跨度变窄，波形变高）；frac_from_bottom 0=底边，1=顶边。"""
        ymin, ymax = self._current_y_window()
        frac = max(0.0, min(1.0, float(frac_from_bottom)))
        span_old = max(1e-12, ymax - ymin)
        base_span = self._y_auto_span if (self._y_auto_span and self._y_auto_span > 0) else span_old
        min_span = max(1e-6, base_span / 50.0)
        max_span = max(min_span * 2.0, base_span * 20.0)
        new_span = max(min_span, min(max_span, span_old * factor))
        v_anchor = ymin + frac * span_old
        new_ymin = v_anchor - frac * new_span
        self._set_y_window(new_ymin, new_ymin + new_span)

    def mouseMoveEvent(self, ev):
        pos = ev.position()
        r = self._plot_rect()

        if self._zero_drag_active:
            # 水平位置调节：零线与整条波形一起水平移动（零点始终钉在最新数据时刻 last，数据不越过 0）。
            # 绝不修改 paused / follow_live，实时演示与采集继续跑；0 右侧仅为空白未来时间窗，无数据。
            dx_sec = (pos.x() - self._zero_drag_start_x) / max(1.0, r.width()) * self.view_span
            if not self.paused and self.follow_live:
                self.view_end_offset = self._zero_drag_start_voff - dx_sec
            else:
                self.view_end_fixed = self._zero_drag_start_vfix - dx_sec
            self.hover_pos = pos if r.contains(pos) else None
            self.viewChanged.emit()
            self.update()
            return

        if self._drag_cursor is not None:
            tq = self._x_to_time(pos.x())
            if self._drag_cursor == "A":
                self.cursor_a_t = tq
            else:
                self.cursor_b_t = tq
            self._emit_measure()
            self.hover_pos = pos if r.contains(pos) else None
            self.update()
            return

        if self._pan_active:
            # 波形跟随鼠标移动：向右拖 -> 窗口向过去移；向下拖 -> 显示中心值增大（曲线向下走）
            if self._pan_mode in ("x", "xy") and r.width() > 0 and self._time_view() is not None:
                dt_sec = -(pos.x() - self._pan_start_x) / r.width() * self.view_span
                new_end = self._pan_start_end + dt_sec
                last = self.state.ring.last_time()
                self.view_end_fixed = new_end
                if self.paused or not self.follow_live:
                    # 已冻结/回看态平移只移动视窗，永不自动解除
                    if not self.stop_on_pan and self.zero_t is None:
                        self.zero_t = last
                elif new_end < last - 1e-4:
                    # 实时态向左拖入历史
                    if self.stop_on_pan:
                        self.follow_live = False
                        self.paused = True
                        self.view_end_offset = 0.0
                        self.zero_t = last
                    else:
                        # 阶跃分析图：仅本地视窗脱离跟随，不置 paused、不停主采集，重绘继续
                        self.follow_live = False
                        self.view_end_offset = 0.0
                        self.zero_t = self._zero_time()
                else:
                    self.view_end_offset = new_end - last if not self.stop_on_pan else 0.0
                    if self.stop_on_pan:
                        self.view_end_fixed = last
                        self.view_end_offset = 0.0
            if self._pan_mode in ("y", "xy") and self._pan_start_ywin is not None and r.height() > 0:
                y0w, y1w = self._pan_start_ywin
                span_y = max(1e-12, y1w - y0w)
                dv = (pos.y() - self._pan_start_y) / r.height() * span_y
                self._set_y_window(y0w + dv, y1w + dv)
            self.hover_pos = pos if r.contains(pos) else None
            self.viewChanged.emit()
            self.update()
            return

        hit = self._hit_cursor(pos)
        self._cursor_hover = hit
        self._zero_hover = False if hit else self._hit_zero_line(pos)
        zone = self._zone_at(pos)
        if hit or self._zero_hover:
            self.setCursor(Qt.SizeHorCursor)
        elif self.cursor_mode and zone == "plot":
            self.setCursor(Qt.CrossCursor)
        elif zone == "x":
            self.setCursor(Qt.SizeHorCursor)
        elif zone == "y":
            self.setCursor(Qt.SizeVerCursor)
        elif zone == "plot":
            self.setCursor(Qt.OpenHandCursor)
        else:
            self.unsetCursor()

        if r.contains(pos):
            self.hover_pos = pos
            self._emit_hover(pos.x())
        else:
            self.hover_pos = None
        self.update()

    def leaveEvent(self, ev):
        if self._drag_cursor is None and not self._pan_active and not self._zero_drag_active:
            self.hover_pos = None
            self._cursor_hover = None
            self._zero_hover = False
            self.unsetCursor()
            self.hoverInfo.emit("")
            self.update()
        super().leaveEvent(ev)

    def _x_to_time(self, x):
        tv = self._time_view()
        r = self._plot_rect()
        if tv is None:
            return 0.0
        t_start, t_end = tv
        frac = max(0.0, min(1.0, (x - r.left()) / max(1.0, r.width())))
        return t_start + frac * (t_end - t_start)

    def mousePressEvent(self, ev):
        pos = ev.position()
        zone = self._zone_at(pos)

        if ev.button() == Qt.RightButton:
            if zone == "plot":
                if self.step_overlay is not None and not (self.cursor_a_t or self.cursor_b_t):
                    self.clear_step_overlay()
                else:
                    self.clear_cursors()
            self.update()
            return

        if ev.button() == Qt.MiddleButton:
            self.reset_view()
            return

        if ev.button() == Qt.LeftButton:
            if zone in ("x", "plot"):
                hit = self._hit_cursor(pos) if zone == "plot" else None
                if hit:
                    self._drag_cursor = hit
                    self._active_cursor = hit
                    return
                # 紫色零参考线/零刻度把手：拖动只移零点，不暂停、不触发点选游标
                if self._hit_zero_line(pos):
                    self._zero_drag_active = True
                    self._zero_drag_start_x = pos.x()
                    self._zero_drag_start_voff = self.view_end_offset
                    self._zero_drag_start_vfix = self.current_view_end()
                    self.setCursor(Qt.SizeHorCursor)
                    self.update()
                    return
            if zone == "plot":
                if self.cursor_mode:
                    # 点选游标：首次点放 A，第二次点放 B，之后移动离点击位置最近的那条
                    if self.cursor_a_t is None:
                        which = "A"
                    elif self.cursor_b_t is None:
                        which = "B"
                    else:
                        r = self._plot_rect()
                        ca = abs(self._cursor_screen_x(self.cursor_a_t, r) - pos.x())
                        cb = abs(self._cursor_screen_x(self.cursor_b_t, r) - pos.x())
                        which = "A" if ca <= cb else "B"
                    tq = self._x_to_time(pos.x())
                    if which == "A":
                        self.cursor_a_t = tq
                    else:
                        self.cursor_b_t = tq
                    self._active_cursor = which
                    self._emit_measure()
                    self.update()
                    return
            if zone in ("x", "y", "plot"):
                self._pan_active = True
                self._pan_mode = "xy" if zone == "plot" else zone
                self._pan_start_x = pos.x()
                self._pan_start_y = pos.y()
                self._pan_start_end = self.current_view_end()
                self._pan_start_ywin = self._current_y_window()
                self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, ev):
        if self._zero_drag_active:
            self._zero_drag_active = False
            pos = ev.position()
            self.setCursor(Qt.SizeHorCursor if self._hit_zero_line(pos) else Qt.OpenHandCursor)
            self.viewChanged.emit()
            self.update()
            return
        if self._drag_cursor is not None:
            self._drag_cursor = None
            self._emit_measure()
        if self._pan_active:
            self._pan_active = False
            self.viewChanged.emit()
            zone = self._zone_at(ev.position())
            if zone == "plot":
                self.setCursor(Qt.OpenHandCursor)
            elif zone == "x":
                self.setCursor(Qt.SizeHorCursor)
            elif zone == "y":
                self.setCursor(Qt.SizeVerCursor)
            else:
                self.unsetCursor()
        self.update()

    def mouseDoubleClickEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self.reset_view()
            self.viewChanged.emit()

    def wheelEvent(self, ev):
        dy = ev.angleDelta().y()
        if dy == 0:
            return
        pos = ev.position()
        zone = self._zone_at(pos)
        if zone is None:
            return
        r = self._plot_rect()
        # 滚轮向上（dy>0）= 放大（窗口跨度缩小）；滚轮向下 = 缩小
        factor = 0.8 if dy > 0 else 1.25
        ev.accept()
        if zone == "x":
            if self._time_view() is not None:
                self._zoom_x_at((pos.x() - r.left()) / max(1.0, r.width()), factor)
        elif zone == "y":
            self._zoom_y_at((r.bottom() - pos.y()) / max(1.0, r.height()), factor)
        else:  # plot：默认以鼠标为锚双向缩放；Shift+滚轮保留仅缩放 Y 的习惯
            if ev.modifiers() & Qt.ShiftModifier:
                self._zoom_y_at((r.bottom() - pos.y()) / max(1.0, r.height()), factor)
            else:
                self._zoom_x_at((pos.x() - r.left()) / max(1.0, r.width()), factor)
                self._zoom_y_at((r.bottom() - pos.y()) / max(1.0, r.height()), factor)
        self.viewChanged.emit()
        self.update()

    # ------------------------------------------------------------------ 读数与游标测量
    def _emit_measure(self):
        ta, tb = self.cursor_a_t, self.cursor_b_t
        if ta is None and tb is None:
            self._measure_text = ""
            self.measureInfo.emit("")
            return
        ring = self.state.ring
        if not len(ring):
            self.measureInfo.emit("")
            return
        ka, kb = self._t_to_index(ta or 0.0), self._t_to_index(tb if tb is not None else (ta or 0.0))
        va, vb = self._values_at_index(ka), self._values_at_index(kb)
        z0 = self._zero_time() if self.relative_time else 0.0
        parts = []
        if ta is not None:
            parts.append("A=%.4fs" % (ring.t[ka] - z0))
        if tb is not None:
            parts.append("B=%.4fs" % (ring.t[kb] - z0))
        if ta is not None and tb is not None:
            dt = abs(tb - ta)
            parts.append("Δt=%.3fms" % (dt * 1000.0))
            if dt > 1e-12:
                parts.append("1/Δt=%.1fHz" % (1.0 / dt))
            st = self.state
            for c in self._visible():
                if c < len(va) and c < len(vb) and va[c] == va[c] and vb[c] == vb[c]:
                    parts.append("%s Δ=%s" % (st.names[c], fmt_num(vb[c] - va[c])))
        self._measure_text = "  ".join(parts)
        self.measureInfo.emit(self._measure_text)

    def _emit_hover(self, x):
        snap = self._snapshot_at_x(x)
        if snap is None:
            return
        t_s, vals, _ = snap
        st = self.state
        dt_hover = (t_s - self._zero_time()) if self.relative_time else t_s
        if abs(dt_hover) < 1e-12:
            dt_hover = 0.0
        parts = ["t=%s" % fmt_num(dt_hover)]
        for c in self._visible():
            if c < len(vals):
                parts.append("%s=%s" % (st.names[c], fmt_num(vals[c])))
        self.hoverInfo.emit("  ".join(parts))

    # ------------------------------------------------------------------ 绘制
    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#151d28"))
        r = self._plot_rect()
        x0, y0, pw, ph = r.left(), r.top(), r.width(), r.height()

        g = QLinearGradient(0, y0, 0, y0 + ph)
        g.setColorAt(0, QColor("#121a25"))
        g.setColorAt(1, QColor("#0f151e"))
        p.fillRect(r, g)
        # 边框
        p.setPen(QPen(QColor("#243244"), 1))
        p.setBrush(Qt.NoBrush)
        p.drawRect(r)

        st = self.state
        ring = st.ring
        tv = self._time_view()
        if tv is None:
            p.setPen(QColor("#8b98a9"))
            p.setFont(QFont(CN_FONT, 10))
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

        dense_series = []
        sparse_series = []
        y_min, y_max = INF, -INF

        B = getattr(ring, "BLOCK", 128)
        for c in vis:
            arr = ring.ch[c]
            n_valid_len = min(i1, len(arr))
            if n_valid_len <= i0:
                continue
            nan_cnt = ring.nan[c] if c < len(ring.nan) else -1
            if nan_cnt >= (n_valid_len - i0):
                continue
            has_nan = nan_cnt > 0
            bmin_c = ring.bmin[c] if (hasattr(ring, "bmin") and c < len(ring.bmin)) else None
            bmax_c = ring.bmax[c] if (hasattr(ring, "bmax") and c < len(ring.bmax)) else None
            use_blk = (bmin_c is not None and bmax_c is not None
                       and (len(bmin_c) + 1) * B >= n_valid_len)
            lo_c, hi_c = INF, -INF
            if dense:
                cmin = [INF] * cols
                cmax = [-INF] * cols
                if use_blk:
                    # 块极值摘要加速：大窗口下每列只扫若干完整块极值 + 两侧边缘小片段（精确不丢尖峰）
                    for j in range(cols):
                        a = bounds[j]
                        b = min(bounds[j + 1], n_valid_len)
                        if b <= a:
                            continue
                        if b - a <= 2 * B:
                            sl = arr[a:b]
                            if has_nan:
                                vals = [v for v in sl if v == v]
                                if vals:
                                    cmin[j] = min(vals)
                                    cmax[j] = max(vals)
                            else:
                                cmin[j] = min(sl)
                                cmax[j] = max(sl)
                            continue
                        bl = (a + B - 1) // B
                        bh = b // B
                        if bl < bh:
                            m_lo = min(bmin_c[bl:bh])
                            m_hi = max(bmax_c[bl:bh])
                            e0 = min(b, bl * B)
                            if e0 > a:
                                sl = arr[a:e0]
                                if has_nan:
                                    sl = [v for v in sl if v == v]
                                if sl:
                                    v1, v2 = min(sl), max(sl)
                                    if v1 < m_lo:
                                        m_lo = v1
                                    if v2 > m_hi:
                                        m_hi = v2
                            s1 = max(a, bh * B)
                            if b > s1:
                                sl = arr[s1:b]
                                if has_nan:
                                    sl = [v for v in sl if v == v]
                                if sl:
                                    v1, v2 = min(sl), max(sl)
                                    if v1 < m_lo:
                                        m_lo = v1
                                    if v2 > m_hi:
                                        m_hi = v2
                            cmin[j], cmax[j] = m_lo, m_hi
                        else:
                            sl = arr[a:b]
                            if has_nan:
                                sl = [v for v in sl if v == v]
                            if sl:
                                cmin[j] = min(sl)
                                cmax[j] = max(sl)
                else:
                    for j in range(cols):
                        a = bounds[j]
                        b = min(bounds[j + 1], n_valid_len)
                        if b > a:
                            vals = [v for v in arr[a:b] if v == v] if has_nan else arr[a:b]
                            if vals:
                                cmin[j] = min(vals)
                                cmax[j] = max(vals)
                lo, hi = min(cmin), max(cmax)
                if lo == INF:
                    continue
                lo_c, hi_c = lo, hi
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
                lo_c, hi_c = lo, hi
            y_min = min(y_min, lo_c)
            y_max = max(y_max, hi_c)

        # 若叠加了阶跃 ±2% 带，确保带线也在视野内
        if self.step_overlay and self.step_overlay.get("ok") and self.show_band:
            y_min = min(y_min, self.step_overlay["band_lo"])
            y_max = max(y_max, self.step_overlay["band_hi"])

        if not dense_series and not sparse_series and y_min == INF:
            p.setPen(QColor("#8b98a9"))
            p.drawText(r, Qt.AlignCenter, "当前窗口内无有效数据（可向右拖动时间轴或点「最新」）")
            return

        # ---- Y 范围与垂直缩放 ----
        if not math.isfinite(y_min) or not math.isfinite(y_max):
            y_min, y_max = -1.0, 1.0
        if y_max - y_min < 1e-9:
            y_max += 0.5
            y_min -= 0.5
        pad = (y_max - y_min) * 0.10
        y_min -= pad
        y_max += pad
        if self.y_fixed is not None:
            # 用户手动缩放/拖动过 Y：锁定显示窗口，不随数据或时间窗变化漂移
            y_min, y_max = self.y_fixed
        else:
            if self.y_sm is not None and self.y_mag == 1.0:
                a = 0.75
                smin = self.y_sm[0] * a + y_min * (1 - a)
                smax = self.y_sm[1] * a + y_max * (1 - a)
                y_min, y_max = min(smin, y_min), max(smax, y_max)
            self.y_sm = (y_min, y_max)
            if self.y_mag != 1.0:
                yc = 0.5 * (y_min + y_max)
                half = 0.5 * (y_max - y_min) / self.y_mag
                y_min, y_max = yc - half, yc + half
        self._y_auto_span = max(1e-9, (self.y_sm[1] - self.y_sm[0]) if self.y_sm else (y_max - y_min))
        self._y_view = (y_min, y_max)
        y_span = max(1e-9, y_max - y_min)

        def mx(t):
            return x0 + (t - t_start) / t_span * pw

        def my(v):
            return y0 + ph - (v - y_min) / y_span * ph

        # ---- 网格与刻度 ----
        p.setFont(QFont(MONO_FONT, 8))
        z0 = self._zero_time()
        # 预先算出十字线 X/Y 标签位置，刻度文字避让标签框，避免蓝框边缘露出半截刻度字
        ch_tag_rect = None
        ch_ty_l = None
        if self.crosshair_enabled and self.hover_pos is not None:
            hx_c = max(x0, min(x0 + pw, self.hover_pos.x()))
            snap_c = self._snapshot_at_x(hx_c)
            if snap_c is not None:
                nx_c = mx(ring.t[snap_c[2]])
                ch_ty_l = max(y0 + 9.5, min(y0 + ph - 9.5, max(y0, min(y0 + ph, self.hover_pos.y()))))
                t_lab_c = _fmt_time(ring.t[snap_c[2]] - z0 if self.relative_time else ring.t[snap_c[2]], t_span)
                p.setFont(QFont(MONO_FONT, 8, QFont.Bold))
                tw_c = p.fontMetrics().horizontalAdvance(t_lab_c) + 12
                tx_l_c = max(x0 - 8, min(x0 + pw - tw_c + 8, nx_c - tw_c / 2.0))
                ch_tag_rect = QRectF(tx_l_c, y0 + ph + 3, tw_c, 21)
            p.setFont(QFont(MONO_FONT, 8))

        y_step = _nice_step(y_span, 5)
        v = math.ceil(y_min / y_step) * y_step
        while v <= y_max + 1e-9:
            y = my(v)
            col = QColor("#33465c") if abs(v) < y_step * 1e-6 else QColor("#1d2836")
            p.setPen(QPen(col, 1))
            p.drawLine(QPointF(x0, y), QPointF(x0 + pw, y))
            if ch_ty_l is None or abs(y - ch_ty_l) > 13.0:
                p.setPen(QColor("#7c8ba0"))
                p.drawText(QRectF(0, y - 8, x0 - 7, 16), Qt.AlignRight | Qt.AlignVCenter,
                           _fmt_axis_val(v, y_step))
            v += y_step

        x_step = _nice_step(t_span, 8)
        u0, u1 = (t_start - z0), (t_end - z0)
        u = math.ceil(u0 / x_step) * x_step
        while u <= u1 + x_step * 1e-6:
            x = mx(u + z0)
            is_zero = self.relative_time and abs(u) < x_step * 1e-6
            if is_zero:
                # VOFA+ 风格零点（可左右拖动，不暂停采集）：紫色虚线 + 轴上紫色短标 + 高亮 0 刻度
                active_z = self._zero_drag_active or self._zero_hover
                p.setPen(QPen(QColor("#c084fc" if active_z else "#a855f7"), 2.0 if active_z else 1.2, Qt.DashLine))
                p.drawLine(QPointF(x, y0), QPointF(x, y0 + ph))
                p.fillRect(QRectF(x - 10, y0 + ph + 1, 20, 4), QColor("#c084fc" if active_z else "#a855f7"))
                p.setPen(QColor("#e9d5ff" if active_z else "#d8b4fe"))
            else:
                p.setPen(QPen(QColor("#1d2836"), 1))
                p.drawLine(QPointF(x, y0), QPointF(x, y0 + ph))
                p.setPen(QColor("#7c8ba0"))
            # 若该刻度文字实际字形与十字线蓝色时间标签框相交/贴得太近，跳过文字只画网格线
            lab = _fmt_x_tick(u, x_step)
            tw_lab = p.fontMetrics().horizontalAdvance(lab) + 4
            glyph_box = QRectF(x - tw_lab / 2.0, y0 + ph + 6, tw_lab, 16)
            collides = ch_tag_rect is not None and ch_tag_rect.adjusted(-2, 0, 2, 0).intersects(glyph_box)
            if not collides:
                p.drawText(QRectF(x - 38, y0 + ph + 6, 76, 16), Qt.AlignHCenter | Qt.AlignTop, lab)
            u += x_step

        # ---- 阶跃 ±2% 带与指标标注 ----
        if self.step_overlay and self.step_overlay.get("ok"):
            so = self.step_overlay
            if self.show_band:
                yb_hi, yb_lo = my(so["band_hi"]), my(so["band_lo"])
                if abs(yb_lo - yb_hi) > 0.5:
                    p.fillRect(QRectF(x0, yb_hi, pw, yb_lo - yb_hi), QColor(74, 222, 128, 20))
                p.setPen(QPen(QColor(74, 222, 128, 170), 1, Qt.DashLine))
                p.drawLine(QPointF(x0, yb_hi), QPointF(x0 + pw, yb_hi))
                p.drawLine(QPointF(x0, yb_lo), QPointF(x0 + pw, yb_lo))
            # t0 阶跃时刻线
            if x0 - 20 <= mx(so["t0"]) <= x0 + pw + 20:
                xt0 = mx(so["t0"])
                p.setPen(QPen(QColor("#e6edf3"), 1.4, Qt.DashLine))
                p.drawLine(QPointF(xt0, y0), QPointF(xt0, y0 + ph))
                p.setPen(QColor("#e6edf3"))
                p.drawText(QPointF(xt0 + 3, y0 + 12), "t0")
            # 峰值点、tr 两点、ts 竖线
            if so.get("t10") is not None and so.get("t90") is not None and math.isfinite(so["tr"]):
                for tt_key, lab in (("t10", "10%"), ("t90", "90%")):
                    tt = so[tt_key]
                    if x0 <= mx(tt) <= x0 + pw:
                        p.setPen(QPen(QColor("#38bdf8"), 1.4))
                        k = self._t_to_index(tt)
                        yp = my(so["y0"] + (0.1 if tt_key == "t10" else 0.9) * so["delta"])
                        p.drawEllipse(QPointF(mx(tt), yp), 3, 3)
                        p.drawText(QPointF(mx(tt) + 4, yp - 6), lab)
            if x0 <= mx(so["t_peak"]) <= x0 + pw and so.get("overshoot", 0) > 0.1:
                xp = mx(so["t_peak"])
                yp = my(so["ext"])
                p.setPen(QPen(QColor("#fb923c"), 1.5))
                p.setBrush(QBrush(QColor("#fb923c")))
                p.drawEllipse(QPointF(xp, yp), 3.5, 3.5)
                p.drawText(QPointF(xp + 5, yp - 6), "σ=%.1f%%" % so["overshoot"])
            if math.isfinite(so.get("ts", float("nan"))) and so["ts"] > 0:
                xt = mx(so["t0"] + so["ts"])
                if x0 <= xt <= x0 + pw:
                    p.setPen(QPen(QColor("#2dd4bf"), 1.4, Qt.DashDotLine))
                    p.drawLine(QPointF(xt, y0 + 14), QPointF(xt, y0 + ph))
                    p.setPen(QColor("#2dd4bf"))
                    p.drawText(QPointF(xt + 4, y0 + ph - 8), "ts")
            # 十字线若被遮挡，后画保证在最上层

        # ---- 波形 ----
        p.setBrush(Qt.NoBrush)
        for c, cmin, cmax in dense_series:
            col = QColor(PALETTE[c % len(PALETTE)])
            p.setPen(QPen(col, 1.4))
            path = QPainterPath()
            for j in range(cols):
                lo = cmin[j]
                if lo == INF:
                    continue
                xx = x0 + j + 0.5
                path.moveTo(xx, my(cmax[j]))
                path.lineTo(xx, my(lo))
            p.drawPath(path)

        for c, segs in sparse_series:
            col = QColor(PALETTE[c % len(PALETTE)])
            p.setPen(QPen(col, 1.7))
            for seg in segs:
                if len(seg) == 1:
                    p.drawEllipse(QPointF(mx(seg[0][0]), my(seg[0][1])), 1.4, 1.4)
                    continue
                path = QPainterPath()
                path.moveTo(mx(seg[0][0]), my(seg[0][1]))
                for tt, vv in seg[1:]:
                    path.lineTo(mx(tt), my(vv))
                p.drawPath(path)

        # ---- Simulink 式可拖拽游标 A/B ----
        if self.cursor_a_t is not None and self.cursor_b_t is not None:
            xa, xb = mx(self.cursor_a_t), mx(self.cursor_b_t)
            if max(xa, xb) >= x0 and min(xa, xb) <= x0 + pw:
                p.fillRect(QRectF(max(x0, min(xa, xb)), y0,
                                  min(pw, abs(xb - xa)), ph), QColor(250, 204, 21, 16))

        for tag, ct, colr in (("A", self.cursor_a_t, "#facc15"),
                              ("B", self.cursor_b_t, "#f472b6")):
            if ct is None:
                continue
            tx = mx(ct)
            if tx < x0 - 2 or tx > x0 + pw + 2:
                continue
            active = (self._drag_cursor == tag or self._cursor_hover == tag or self._active_cursor == tag)
            pen_w = 2.2 if (self._drag_cursor == tag or self._cursor_hover == tag) else 1.5
            p.setPen(QPen(QColor(colr), pen_w, Qt.DashLine if not self._drag_cursor else Qt.SolidLine))
            p.drawLine(QPointF(tx, y0), QPointF(tx, y0 + ph))
            # 顶部把手胶囊
            hr = QRectF(tx - 11, y0 + 1, 22, 18)
            p.setPen(QPen(QColor(colr), 1.2))
            p.setBrush(QBrush(QColor(colr) if active else QColor("#151d28")))
            p.drawRoundedRect(hr, 4, 4)
            p.setPen(QColor("#10151c") if active else QColor(colr))
            p.setFont(QFont(MONO_FONT, 9, QFont.Bold))
            p.drawText(hr, Qt.AlignCenter, tag)

            snap = self._snapshot_at_x(tx)
            if snap is not None:
                vals = snap[1]
                p.setBrush(QColor(colr))
                p.setPen(Qt.NoPen)
                for c in vis:
                    if c < len(vals) and vals[c] == vals[c]:
                        p.drawEllipse(QPointF(mx(ring.t[snap[2]]), my(vals[c])), 2.4, 2.4)

        # ---- 悬停十字虚线 + 轴值标签 + 读数浮框 ----
        if self.crosshair_enabled and self.hover_pos is not None:
            hx = max(x0, min(x0 + pw, self.hover_pos.x()))
            hy = max(y0, min(y0 + ph, self.hover_pos.y()))
            snap = self._snapshot_at_x(hx)
            if snap is not None:
                t_s, vals, k = snap
                nx = mx(ring.t[k])
                p.setPen(QPen(QColor(148, 196, 255, 175), 1.1, Qt.DashLine))
                p.drawLine(QPointF(nx, y0), QPointF(nx, y0 + ph))
                p.drawLine(QPointF(x0, hy), QPointF(x0 + pw, hy))

                # 曲线交点圆点
                for c in vis:
                    arr = ring.ch[c]
                    if k < len(arr) and arr[k] == arr[k]:
                        yy = my(arr[k])
                        if y0 - 4 <= yy <= y0 + ph + 4:
                            p.setBrush(QBrush(QColor(PALETTE[c % len(PALETTE)])))
                            p.setPen(QPen(QColor("#0b1017"), 1))
                            p.drawEllipse(QPointF(nx, yy), 3.5, 3.5)

                # 横轴时间标签（相对模式下与 X 轴刻度一致显示相对零点的时间）
                t_lab = _fmt_time(ring.t[k] - z0 if self.relative_time else ring.t[k], t_span)
                p.setFont(QFont(MONO_FONT, 8, QFont.Bold))
                tw = p.fontMetrics().horizontalAdvance(t_lab) + 12
                tx_l = max(x0 - 8, min(x0 + pw - tw + 8, nx - tw / 2.0))
                p.setPen(Qt.NoPen)
                p.setBrush(QColor("#38bdf8"))
                p.drawRoundedRect(QRectF(tx_l, y0 + ph + 3, tw, 21), 4, 4)
                p.setPen(QColor("#06202c"))
                p.drawText(QRectF(tx_l, y0 + ph + 3, tw, 21), Qt.AlignCenter, t_lab)

                # 纵轴数值标签（鼠标 Y 对应值）
                v_mouse = y_max - (hy - y0) / ph * y_span
                y_lab = fmt_num(v_mouse)
                p.setFont(QFont(MONO_FONT, 8, QFont.Bold))
                th = 19
                ty_l = max(y0 + th / 2.0, min(y0 + ph - th / 2.0, hy))
                p.setPen(Qt.NoPen)
                p.setBrush(QColor("#38bdf8"))
                p.drawRoundedRect(QRectF(2, ty_l - th / 2.0, x0 - 6, th), 4, 4)
                p.setPen(QColor("#06202c"))
                p.drawText(QRectF(2, ty_l - th / 2.0, x0 - 6, th), Qt.AlignCenter, y_lab)

                # 读数浮框（智能避让鼠标位置）
                lines = ["t = %s s" % fmt_num(ring.t[k] - z0 if self.relative_time else ring.t[k])]
                colors = [QColor("#cbd5e1")]
                for c in vis[:10]:
                    v = vals[c] if c < len(vals) else float("nan")
                    lines.append("%s = %s" % (st.names[c], fmt_num(v)))
                    colors.append(QColor(PALETTE[c % len(PALETTE)]))
                p.setFont(QFont(MONO_FONT, 9))
                fm = p.fontMetrics()
                bw = max(fm.horizontalAdvance(s) for s in lines) + 22
                bh = fm.height() * len(lines) + 12
                bx = nx + 14
                by = hy + 14
                if bx + bw > x0 + pw - 4:
                    bx = nx - bw - 14
                if by + bh > y0 + ph - 4:
                    by = hy - bh - 14
                bx = max(x0 + 4, min(x0 + pw - bw - 4, bx))
                by = max(y0 + 4, min(y0 + ph - bh - 4, by))
                bg = QColor("#0b1017")
                bg.setAlpha(232)
                p.setBrush(QBrush(bg))
                p.setPen(QPen(QColor("#33465c"), 1))
                p.drawRoundedRect(QRectF(bx, by, bw, bh), 6, 6)
                for idx, ln in enumerate(lines):
                    ly = by + 6 + fm.ascent() + idx * fm.height()
                    if idx > 0:
                        p.setBrush(QBrush(colors[idx]))
                        p.setPen(Qt.NoPen)
                        p.drawRect(QRectF(bx + 6, ly - 8, 7, 7))
                    p.setPen(colors[idx])
                    p.drawText(QPointF(bx + (16 if idx > 0 else 10), ly), ln)


# ============================================================================
# Bode 频响绘图控件
# ============================================================================
class BodeWidget(QWidget):
    """幅频 + 相频上下双子图。mode: 'L' 开环 L(PM/GM) / 'T' 闭环 T(带宽) / 'S4' 四通道幅值。"""

    hoverInfo = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.mode = "L"
        self.result = None          # analyze_frf 返回 dict
        self.theory = None          # {freqs, l_db, l_ph, t_db, t_ph} 解析曲线
        self.ref_curve = None       # {freqs, db, ph, label, kind}
        self.show_theory = True
        self.hover_pos = None
        self._hover_band = None     # 'mag' / 'ph'
        self.setMouseTracking(True)
        self.setMinimumHeight(360)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_data(self, result, mode="L", theory=None, ref_curve=None, show_theory=True):
        self.result = result
        self.mode = mode
        self.theory = theory
        self.ref_curve = ref_curve
        self.show_theory = show_theory
        self.update()

    def _rects(self):
        ml, mr, mt, mb, gap = 66, 22, 20, 32, 30
        w = max(80.0, self.width() - ml - mr)
        h_total = max(120.0, self.height() - mt - mb - gap)
        h1 = h_total * 0.52
        h2 = h_total - h1
        r1 = QRectF(ml, mt, w, h1)
        r2 = QRectF(ml, mt + h1 + gap, w, h2)
        return r1, r2

    def _log_range(self):
        if self.result and self.result.get("ok"):
            fs = self.result["freqs"]
            fmin, fmax = fs[0], fs[-1]
        else:
            fmin, fmax = 1.0, 2000.0
        l0, l1 = math.log10(max(1e-6, fmin * 0.9)), math.log10(max(fmin * 2, fmax * 1.08))
        return l0, l1

    def _mx_factory(self, r):
        l0, l1 = self._log_range()
        def mx(f):
            if f <= 0:
                return r.left()
            return r.left() + (math.log10(f) - l0) / (l1 - l0) * r.width()
        return mx

    @staticmethod
    def _polyline(p, xs, ys, rect, color, width=1.8, dash=None, dots=False, clip_y=True):
        p.setBrush(Qt.NoBrush)
        pen = QPen(color, width)
        if dash:
            pen.setStyle(dash)
        p.setPen(pen)
        path = QPainterPath()
        started = False
        for x, y in zip(xs, ys):
            if not (math.isfinite(x) and math.isfinite(y)):
                started = False
                continue
            yc = max(rect.top() - 1000, min(rect.bottom() + 1000, y))
            if not started:
                path.moveTo(x, yc)
                started = True
            else:
                path.lineTo(x, yc)
        p.drawPath(path)
        if dots:
            p.setBrush(QBrush(color))
            p.setPen(Qt.NoPen)
            for x, y in zip(xs, ys):
                if math.isfinite(x) and math.isfinite(y) and rect.top() - 4 <= y <= rect.bottom() + 4:
                    p.drawEllipse(QPointF(x, y), 2.8, 2.8)

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(0, 0, self.width(), self.height(), QColor("#151d28"))
        r1, r2 = self._rects()
        for r in (r1, r2):
            p.fillRect(r, QColor("#101722"))
            p.setPen(QPen(QColor("#243244"), 1))
            p.setBrush(Qt.NoBrush)
            p.drawRect(r)

        res = self.result
        if not res or not res.get("ok"):
            p.setPen(QColor("#8b98a9"))
            p.setFont(QFont(CN_FONT, 11))
            p.drawText(self.rect(), Qt.AlignCenter,
                       "暂无频响数据\n点击「演示模型扫频」、或「导入频响 CSV」（可直接导入 simulation/results/sweep_dft.csv）")
            return

        fs = res["freqs"]
        mx = self._mx_factory(r1)
        l0, l1 = self._log_range()
        p.setFont(QFont(MONO_FONT, 8))

        # ---- X 对数刻度 ----
        x_ticks = []
        e0 = int(math.floor(l0))
        e1 = int(math.ceil(l1))
        for e in range(e0, e1 + 1):
            for m in (1, 2, 5):
                f = m * (10.0 ** e)
                xf = mx(f)
                if r1.left() - 1 <= xf <= r1.right() + 1:
                    x_ticks.append((xf, f, m == 1))
        for r in (r1, r2):
            for xf, f, major in x_ticks:
                p.setPen(QPen(QColor("#263547" if major else "#1b2634"), 1))
                p.drawLine(QPointF(xf, r.top()), QPointF(xf, r.bottom()))
                if major:
                    lab = ("%g Hz" % f) if f < 1000 else ("%.0fk" % (f / 1000.0) if f % 1000 == 0 else "%.1fk" % (f / 1000.0))
                    p.setPen(QColor("#7c8ba0"))
                    p.drawText(QRectF(xf - 32, r2.bottom() + 6, 64, 16), Qt.AlignHCenter | Qt.AlignTop, lab)
        p.setPen(QColor("#7c8ba0"))
        p.drawText(QRectF(r2.left(), r2.bottom() + 6, r2.width(), 16), Qt.AlignHCenter | Qt.AlignTop, "频率 f (Hz, 对数轴)")

        # ---- 确定各模式要画的曲线集合 ----
        # mag_curves: (label, xs_f, db_vals, color, dash, dots)
        mag_curves = []
        ph_curves = []
        col_l = QColor("#38bdf8")
        col_t = QColor("#4ade80")

        if self.mode == "L":
            mag_curves.append(("实测反推 L", fs, res["l_db"], col_l, None, True))
            ph_curves.append(("实测反推 L", fs, res["l_ph"], col_l, None, True))
            if self.show_theory and self.theory and len(self.theory.get("freqs", [])) > 1:
                tf = self.theory["freqs"]
                mag_curves.append(("解析 L(模型)", tf, self.theory["l_db"], QColor("#facc15"), Qt.DashLine, False))
                ph_curves.append(("解析 L(模型)", tf, self.theory["l_ph"], QColor("#facc15"), Qt.DashLine, False))
        elif self.mode == "T":
            mag_curves.append(("实测 T", fs, res["t_db"], col_t, None, True))
            ph_curves.append(("实测 T", fs, res["t_ph"], col_t, None, True))
            if self.show_theory and self.theory and len(self.theory.get("freqs", [])) > 1:
                tf = self.theory["freqs"]
                mag_curves.append(("解析 T(模型)", tf, self.theory["t_db"], QColor("#facc15"), Qt.DashLine, False))
                ph_curves.append(("解析 T(模型)", tf, self.theory["t_ph"], QColor("#facc15"), Qt.DashLine, False))
        else:  # S4
            mag_curves.extend([
                ("S = 1/(1+L)", fs, res["s_db"], QColor("#38bdf8"), None, False),
                ("T = L/(1+L)", fs, res["t_db"], QColor("#4ade80"), None, False),
                ("CS = C/(1+L)", fs, res["cs_db"], QColor("#fb923c"), None, False),
                ("PS = T/C", fs, res["ps_db"], QColor("#a78bfa"), None, False),
            ])

        # 参考 CSV 曲线叠加（闭环 T 曲线只在 T 模式或叠加到当前幅值图）
        ref_note = ""
        if self.ref_curve and self.ref_curve.get("db"):
            rf = self.ref_curve["freqs"]
            rdb = self.ref_curve["db"]
            rph = self.ref_curve.get("ph")
            rc = QColor("#cbd5e1")
            mag_curves.append((self.ref_curve.get("label", "参考CSV"), rf, rdb, rc, Qt.DotLine, False))
            if rph and self.mode != "S4" and len(rph) == len(rf):
                ph_curves.append((self.ref_curve.get("label", "参考CSV"), rf, rph, rc, Qt.DotLine, False))
            ref_note = " · 灰点线为参考 CSV"

        # ---- 自动 Y 范围 ----
        all_db = [v for _, _, vals, _, _, _ in mag_curves for v in vals if math.isfinite(v) and v > -120]
        db_lo = min(all_db) if all_db else -20.0
        db_hi = max(all_db) if all_db else 10.0
        if db_hi - db_lo < 6.0:
            db_hi += 3.0
            db_lo -= 3.0
        db_pad = (db_hi - db_lo) * 0.10
        db_min, db_max = db_lo - db_pad, db_hi + db_pad

        all_ph = [v for _, _, vals, _, _, _ in ph_curves for v in vals if math.isfinite(v)]
        ph_min = min(all_ph + [-180.0]) if all_ph else -180.0
        ph_max = max(all_ph + [0.0]) if all_ph else 0.0
        ph_min -= 12.0
        ph_max += 12.0

        def my_db(v, r):
            return r.top() + r.height() * (1.0 - (v - db_min) / max(1e-9, db_max - db_min))

        def my_ph(v, r):
            return r.top() + r.height() * (1.0 - (v - ph_min) / max(1e-9, ph_max - ph_min))

        # ---- 画 Y 网格与标签 ----
        for r, vmin, vmax, fmt_s in (
            (r1, db_min, db_max, "dB"),
            (r2, ph_min, ph_max, "°"),
        ):
            step = _nice_step(vmax - vmin, 5)
            v = math.ceil(vmin / step) * step
            while v <= vmax + 1e-9:
                y = (my_db(v, r) if r is r1 else my_ph(v, r))
                p.setPen(QPen(QColor("#1d2836"), 1))
                p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y))
                p.setPen(QColor("#7c8ba0"))
                p.drawText(QRectF(2, y - 8, r.left() - 8, 16), Qt.AlignRight | Qt.AlignVCenter,
                           ("%g" % round(v, 4)))
                v += step
            p.setPen(QColor("#8b98a9"))
            p.drawText(QRectF(r.left() + 6, r.top() + 2, 120, 16), Qt.AlignLeft | Qt.AlignTop, fmt_s)

        # 关键参考线：0dB、-180°
        y0db = my_db(0.0, r1)
        if r1.top() <= y0db <= r1.bottom():
            p.setPen(QPen(QColor("#64748b"), 1.2, Qt.DashLine))
            p.drawLine(QPointF(r1.left(), y0db), QPointF(r1.right(), y0db))
        ym180 = my_ph(-180.0, r2)
        if r2.top() <= ym180 <= r2.bottom():
            p.setPen(QPen(QColor("#ef4444"), 1.2, Qt.DashLine))
            p.drawLine(QPointF(r2.left(), ym180), QPointF(r2.right(), ym180))
            p.setPen(QColor("#f87171"))
            p.drawText(QPointF(r2.right() - 80, ym180 - 4), "-180°")

        summ = res.get("summary", {})

        # ---- PM / GM / 带宽 辅助线与标记 ----
        if self.mode == "L":
            # 画 0dB 交越点及 PM 标注
            for f_c, pm_c in zip(summ.get("cross_freqs", []), summ.get("cross_pms", [])):
                xc = mx(f_c)
                if not (r1.left() <= xc <= r1.right()):
                    continue
                p.setPen(QPen(QColor(56, 189, 248, 110), 1, Qt.DotLine))
                p.drawLine(QPointF(xc, r1.top()), QPointF(xc, r2.bottom()))
                # 幅频 0dB 点
                p.setBrush(QBrush(QColor("#38bdf8")))
                p.setPen(QPen(QColor("#0b1017"), 1))
                p.drawEllipse(QPointF(xc, y0db), 4, 4)
                # 相频交越相位点 + 与 -180° 间距
                ph_c = 180.0 - pm_c
                yph_c = my_ph(ph_c, r2)
                p.setBrush(QBrush(QColor("#f472b6")))
                p.drawEllipse(QPointF(xc, yph_c), 4, 4)
                # PM 括号箭头
                p.setPen(QPen(QColor("#facc15"), 1.8))
                p.drawLine(QPointF(xc, yph_c), QPointF(xc, ym180))
                p.drawLine(QPointF(xc - 5, yph_c), QPointF(xc + 5, yph_c))
                p.drawLine(QPointF(xc - 5, ym180), QPointF(xc + 5, ym180))
                p.setPen(QColor("#facc15"))
                p.setFont(QFont(MONO_FONT, 9, QFont.Bold))
                lx = min(r2.right() - 150, xc + 7)
                p.drawText(QPointF(lx, (yph_c + ym180) / 2.0), "PM=%.1f°" % pm_c)
            gm_f = summ.get("gm_freq", float("nan"))
            gm_db = summ.get("gm_db", float("nan"))
            if math.isfinite(gm_f) and math.isfinite(gm_db):
                xg = mx(gm_f)
                yg = my_db(gm_db, r1)
                p.setBrush(QBrush(QColor("#fb923c")))
                p.setPen(Qt.NoPen)
                p.drawEllipse(QPointF(xg, yg), 4, 4)
                p.drawEllipse(QPointF(xg, y0db), 3, 3)
                p.setPen(QColor("#fb923c"))
                p.setFont(QFont(MONO_FONT, 9, QFont.Bold))
                p.drawText(QPointF(min(r1.right() - 130, xg + 6), yg - 6),
                           "GM=%s" % (("%.1f dB" % gm_db) if gm_db > -900 else "∞"))

        elif self.mode == "T":
            bw = summ.get("bw_hz", float("nan"))
            y_t_dc = my_db(summ.get("t_dc_db", 0.0) - 3.0103, r1)
            p.setPen(QPen(QColor(74, 222, 128, 120), 1, Qt.DotLine))
            p.drawLine(QPointF(r1.left(), y_t_dc), QPointF(r1.right(), y_t_dc))
            p.setPen(QColor("#4ade80"))
            p.setFont(QFont(MONO_FONT, 8))
            p.drawText(QPointF(r1.right() - 120, y_t_dc - 4), "-3dB")
            if math.isfinite(bw) and r1.left() <= mx(bw) <= r1.right():
                xb = mx(bw)
                p.setPen(QPen(QColor(74, 222, 128, 160), 1, Qt.DashLine))
                p.drawLine(QPointF(xb, r1.top()), QPointF(xb, r2.bottom()))
                p.setBrush(QBrush(QColor("#4ade80")))
                p.setPen(Qt.NoPen)
                p.drawEllipse(QPointF(xb, y_t_dc), 4.5, 4.5)
                p.setPen(QColor("#4ade80"))
                p.setFont(QFont(MONO_FONT, 9, QFont.Bold))
                p.drawText(QPointF(min(r1.right() - 140, xb + 6), y_t_dc + 14), "fc=%.0f Hz" % bw)

        # ---- 曲线绘制 ----
        for label, flist, vals, col, dash, dots in mag_curves:
            xs = [mx(f) for f in flist]
            ys = [my_db(v, r1) for v in vals]
            self._polyline(p, xs, ys, r1, col, width=1.8 if not dash else 1.3, dash=dash, dots=dots)

        for label, flist, vals, col, dash, dots in ph_curves:
            xs = [mx(f) for f in flist]
            ys = [my_ph(v, r2) for v in vals]
            self._polyline(p, xs, ys, r2, col, width=1.8 if not dash else 1.3, dash=dash, dots=dots)

        # ---- 图例 ----
        legends = [(lb, col, dash) for lb, _, _, col, dash, _ in mag_curves]
        lx = r1.left() + 48
        ly = r1.top() + 12
        p.setFont(QFont(CN_FONT, 8))
        for idx, (lb, col, dash) in enumerate(legends[:6]):
            row = idx // 3
            col_i = idx % 3
            x = lx + col_i * 140
            y = ly + row * 16
            p.setPen(QPen(col, 2, dash if dash else Qt.SolidLine))
            p.drawLine(QPointF(x, y), QPointF(x + 18, y))
            p.setPen(QColor("#cbd5e1"))
            p.drawText(QPointF(x + 22, y + 4), lb)

        # ---- 十字线读数 ----
        if self.hover_pos is not None and self._hover_band is not None:
            r_act = r1 if self._hover_band == "mag" else r2
            hx = max(r1.left(), min(r1.right(), self.hover_pos.x()))
            hy = max(r_act.top(), min(r_act.bottom(), self.hover_pos.y()))
            lx_m = l0 + (hx - r1.left()) / r1.width() * (l1 - l0)
            f_m = 10.0 ** lx_m

            p.setPen(QPen(QColor(148, 196, 255, 175), 1.1, Qt.DashLine))
            p.drawLine(QPointF(hx, r1.top()), QPointF(hx, r2.bottom()))
            p.drawLine(QPointF(r_act.left(), hy), QPointF(r_act.right(), hy))

            # 轴标签：X 频率
            flab = ("%.2f Hz" % f_m) if f_m < 100 else ("%.1f Hz" % f_m if f_m < 1000 else "%.3f kHz" % (f_m / 1000.0))
            _draw_box_text(p, hx - 42, r2.bottom() + 15, flab, bg=QColor("#38bdf8"), fg=QColor("#06202c"))
            # 轴标签：Y 数值
            if self._hover_band == "mag":
                vm = db_max - (hy - r1.top()) / r1.height() * (db_max - db_min)
                yl = "%.1f dB" % vm
            else:
                vm = ph_max - (hy - r2.top()) / r2.height() * (ph_max - ph_min)
                yl = "%.1f°" % vm
            p.setFont(QFont(MONO_FONT, 8, QFont.Bold))
            wtag = p.fontMetrics().horizontalAdvance(yl) + 10
            ty_l = max(r_act.top() + 10, min(r_act.bottom() - 10, hy))
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#38bdf8"))
            p.drawRoundedRect(QRectF(2, ty_l - 11, max(wtag, r1.left() - 6), 22), 4, 4)
            p.setPen(QColor("#06202c"))
            p.drawText(QRectF(2, ty_l - 11, max(wtag, r1.left() - 6), 22), Qt.AlignCenter, yl)

            # 插值读最近频点的曲线数值（线性插值）
            info_lines = ["f = %s" % flab]
            # 实测 L/T
            idx = bisect_left(fs, f_m)
            idx = max(1, min(len(fs) - 1, idx))
            f_a, f_b = fs[idx - 1], fs[idx]
            fa = (lx_m - math.log10(f_a)) / max(1e-12, math.log10(f_b) - math.log10(f_a))
            fa = max(0.0, min(1.0, fa))
            ldb = res["l_db"][idx - 1] + fa * (res["l_db"][idx] - res["l_db"][idx - 1])
            lph = res["l_ph"][idx - 1] + fa * (res["l_ph"][idx] - res["l_ph"][idx - 1])
            tdb = res["t_db"][idx - 1] + fa * (res["t_db"][idx] - res["t_db"][idx - 1])
            tph = res["t_ph"][idx - 1] + fa * (res["t_ph"][idx] - res["t_ph"][idx - 1])
            info_lines.append("L: %.2f dB, %.1f°" % (ldb, lph))
            info_lines.append("T: %.2f dB, %.1f°" % (tdb, tph))
            if self._hover_band == "mag":
                info_lines.append("光标 Y: %.2f dB" % (db_max - (hy - r1.top()) / r1.height() * (db_max - db_min)))
            else:
                info_lines.append("光标 Y: %.2f°" % (ph_max - (hy - r2.top()) / r2.height() * (ph_max - ph_min)))

            p.setFont(QFont(MONO_FONT, 9))
            fm = p.fontMetrics()
            bw = max(fm.horizontalAdvance(s) for s in info_lines) + 16
            bh = fm.height() * len(info_lines) + 10
            bx = hx + 14
            by = hy + 14
            if bx + bw > r1.right() - 4:
                bx = hx - bw - 14
            if by + bh > r_act.bottom() - 4:
                by = hy - bh - 14
            by = max(r_act.top() + 4, min(r_act.bottom() - bh - 4, by))
            bg = QColor("#0b1017")
            bg.setAlpha(232)
            p.setBrush(QBrush(bg))
            p.setPen(QPen(QColor("#33465c"), 1))
            p.drawRoundedRect(QRectF(bx, by, bw, bh), 6, 6)
            p.setPen(QColor("#e6edf3"))
            for i2, s in enumerate(info_lines):
                p.drawText(QPointF(bx + 8, by + 5 + fm.ascent() + i2 * fm.height()), s)
            self.hoverInfo.emit("f=%s · L=%.2fdB/%.1f° · T=%.2fdB/%.1f°" % (flab, ldb, lph, tdb, tph))
        else:
            self.hoverInfo.emit("")

    def mouseMoveEvent(self, ev):
        r1, r2 = self._rects()
        pos = ev.position()
        self.hover_pos = pos
        if r1.contains(pos):
            self._hover_band = "mag"
        elif r2.contains(pos):
            self._hover_band = "ph"
        else:
            self._hover_band = None
        self.update()

    def leaveEvent(self, ev):
        self.hover_pos = None
        self._hover_band = None
        self.hoverInfo.emit("")
        self.update()

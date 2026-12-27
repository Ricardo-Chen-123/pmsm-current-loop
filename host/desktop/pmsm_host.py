# -*- coding: utf-8 -*-
"""
PMSM 电流环上位机（桌面版 v0.3，PySide6）

功能页签：
1. 实时波形：十字虚线横纵轴读数、Simulink 式可拖拽游标 A/B、示波器式停止采集(STOP)与历史时间轴、
   分区滚轮缩放（X轴调X / Y轴调Y / 图内以鼠标为中心双向缩放）、左键二维拖动波形、双击复位；
   上行兼容 JustFloat 二进制与 FireWater / name=value 文本混合流，日志行不误计解析错误。
2. 参数与阶跃：Kp/Ki/Kpd/Kid/Ilim 下发与回执同步、阶跃测试自动计算超调 σ%、上升 tr、
   调节 ts(±2%)、峰值 tp、稳态误差与纹波，±2% 带与标记点波形标注，内置闭环模型联动演示。
3. 频域自验证：仿真 DFT 扫频（后台线程）/ CSV 导入（兼容 simulation/results/sweep_dft.csv）/
   板载 SWEEP 命令通道，由 T 反推 L=T/(1-T) 得 PM/GM/带宽/等效延时/Ms，绘制 Bode 并叠加解析曲线。

运行：python pmsm_host.py          （--demo 启动即进演示模式）
打包：build_exe.bat                （生成 dist/PMSM_Host.exe）
"""
import sys
import os
import csv
import math
import re
import time
import threading

from PySide6.QtCore import Qt, QThread, Signal, QTimer, QRectF, QSettings
from PySide6.QtGui import QPainter, QColor, QPen, QFont, QPixmap
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QFrame, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QComboBox, QLineEdit, QCheckBox,
    QPlainTextEdit, QSizePolicy, QFileDialog, QSpinBox, QDoubleSpinBox,
    QMessageBox, QScrollBar, QSlider, QTabWidget, QScrollArea, QProgressBar,
)
import serial
import serial.tools.list_ports

import pmsm_analysis as ana
from pmsm_analysis import (
    Ring, parse_line, parse_names, fmt_num, fmt_param,
    MAX_RING, MAX_REC, DEFAULT_NAMES, PALETTE, PARAM_SPECS,
    StreamParser, classify_line, compute_step_metrics, analyze_frf,
    run_sim_sweep, make_log_freqs, analytic_T, analytic_L, load_frf_csv,
    DemoCurrentLoop,
)
from pmsm_widgets import WaveformWidget, BodeWidget, MIN_VIEW_SPAN

APP_TITLE = "PMSM 电流环上位机"
APP_VER = "v0.4.4"

QSS = """
QWidget { color:#e6edf3; font-family:"Microsoft YaHei UI","Segoe UI"; font-size:13px; }
QMainWindow, QWidget#root, QScrollArea > QWidget > QWidget { background:#0e131a; }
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
QLabel#statVal { font-family:Consolas; font-size:18px; font-weight:700; }
QLabel#metricVal { font-family:Consolas; font-size:22px; font-weight:700; color:#38bdf8; }
QLabel#chName { font-family:Consolas; font-size:12px; }
QLabel#chVal { font-family:Consolas; font-size:11px; color:#cbd5e1; }
QLabel#readout { font-family:Consolas; font-size:11px; color:#cbd5e1; }
QLabel#measure { font-family:Consolas; font-size:11px; color:#facc15; }
QLabel#pill { font-size:11px; color:#8b98a9; background:#1a2431; border:1px solid #253244;
    border-radius:9px; padding:2px 8px; }
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {
    background:#1a2431; border:1px solid #253244; border-radius:6px; padding:4px 6px;
    selection-background-color:#22405a;
}
QComboBox:focus, QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus { border-color:#38bdf8; }
QComboBox::drop-down { border:none; width:18px; }
QComboBox QAbstractItemView { background:#1a2431; border:1px solid #253244;
    selection-background-color:#22405a; color:#e6edf3; outline:none; }
QPushButton { background:#1a2431; border:1px solid #253244; border-radius:6px; padding:5px 10px; }
QPushButton:hover { border-color:#3b4f68; background:#202c3c; }
QPushButton:pressed { background:#16202c; }
QPushButton:checked { background:#164e63; border-color:#38bdf8; color:#7dd3fc; font-weight:700; }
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
QTabWidget::pane { border:none; background:#0e131a; }
QTabBar::tab { background:#151d28; color:#8b98a9; padding:8px 20px; margin-right:5px;
    border:1px solid #253244; border-top-left-radius:8px; border-top-right-radius:8px; font-weight:700; }
QTabBar::tab:selected { background:#182332; color:#38bdf8; border-color:#38bdf8; }
QTabBar::tab:hover { color:#e6edf3; }
QSlider::groove:horizontal { height:4px; background:#253244; border-radius:2px; }
QSlider::handle:horizontal { background:#38bdf8; width:12px; margin:-4px 0; border-radius:6px; }
QScrollBar:vertical { background:transparent; width:8px; margin:0; }
QScrollBar::handle:vertical { background:#2a394d; border-radius:4px; min-height:24px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height:0; }
QScrollBar:horizontal { background:#0f151e; height:16px; border-radius:6px; margin:0; }
QScrollBar::handle:horizontal { background:#2f4158; border-radius:6px; min-width:36px; }
QScrollBar::handle:horizontal:hover { background:#38bdf8; }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width:0; }
QProgressBar { background:#1a2431; border:1px solid #253244; border-radius:5px; height:14px;
    text-align:center; font-size:10px; }
QProgressBar::chunk { background:#0ea5e9; border-radius:4px; }
"""


def _esc(s):
    return (str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


def _safe_float(s, default=float("nan")):
    try:
        return float(s)
    except (TypeError, ValueError):
        return default


# ----------------------------------------------------------------------------
# 串口线程：底层字节流交给 StreamParser 做 JustFloat/ASCII 混合解析
# ----------------------------------------------------------------------------
class SerialWorker(QThread):
    events = Signal(list)
    error = Signal(str)

    def __init__(self, port, baud):
        super().__init__()
        self.port = port
        self.baud = baud
        self._stop = False
        self.ser = None
        self._wlock = threading.Lock()
        self.parser = StreamParser()

    def run(self):
        try:
            self.ser = serial.Serial(self.port, int(self.baud), timeout=0.05)
        except Exception as e:
            self.error.emit(str(e))
            return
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
                evs = self.parser.feed(data)
                if evs:
                    self.events.emit(evs)
        finally:
            try:
                with self._wlock:
                    if self.ser:
                        self.ser.close()
            except Exception:
                pass

    def send(self, text):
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
        self.wait(500)


# ----------------------------------------------------------------------------
# 后台仿真扫频线程
# ----------------------------------------------------------------------------
class SweepWorker(QThread):
    progress = Signal(int, int, float)
    done = Signal(list)

    def __init__(self, freqs, amp, m_cyc, settle_s, kp, ki, r_ohm, l_h, ts_s, u_max=12.0):
        super().__init__()
        self.freqs = freqs
        self.kw = dict(amp=amp, m_cyc=m_cyc, settle_s=settle_s, kp=kp, ki=ki,
                       r_ohm=r_ohm, l_h=l_h, ts_s=ts_s, u_max=u_max)
        self._cancel = False

    def cancel(self):
        self._cancel = True

    def run(self):
        def cb(done, total, fe):
            self.progress.emit(done, total, fe)

        rows = run_sim_sweep(
            self.freqs, progress_cb=cb,
            cancel_fn=lambda: self._cancel, **self.kw
        )
        if not self._cancel:
            self.done.emit(rows)


# ----------------------------------------------------------------------------
# 滑块 + 数字框双向同步的参数行
# ----------------------------------------------------------------------------
class ParamRow(QWidget):
    def __init__(self, label, vmin, vmax, default, step, decimals=3, suffix="", on_edited=None):
        super().__init__()
        self.vmin, self.vmax, self.step, self.decimals = vmin, vmax, step, decimals
        self.factor = 10 ** decimals
        self._syncing = False
        self._on_edited = on_edited

        h = QHBoxLayout(self)
        h.setContentsMargins(0, 1, 0, 1)
        h.setSpacing(6)
        lab = QLabel(label)
        lab.setMinimumWidth(72)
        lab.setObjectName("muted")
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, int(round((vmax - vmin) / step)))
        self.spin = QDoubleSpinBox()
        self.spin.setDecimals(decimals)
        self.spin.setRange(vmin, vmax)
        self.spin.setSingleStep(step)
        self.spin.setSuffix(suffix)
        self.spin.setMinimumWidth(86)
        self.spin.setMaximumWidth(104)
        h.addWidget(lab)
        h.addWidget(self.slider, 1)
        h.addWidget(self.spin)

        self.slider.valueChanged.connect(self._from_slider)
        self.spin.valueChanged.connect(self._from_spin)
        self.spin.valueChanged.connect(self._notify)
        self.set_value(default)

    def _from_slider(self, iv):
        if self._syncing:
            return
        self._syncing = True
        v = self.vmin + iv * self.step
        self.spin.setValue(v)
        self._syncing = False

    def _from_spin(self, v):
        if self._syncing:
            return
        self._syncing = True
        iv = int(round((v - self.vmin) / self.step))
        self.slider.setValue(max(self.slider.minimum(), min(self.slider.maximum(), iv)))
        self._syncing = False

    def _notify(self, v):
        if not self._syncing and self._on_edited:
            self._on_edited(v)

    def set_value(self, v):
        self._syncing = True
        self.spin.setValue(v)
        iv = int(round((v - self.vmin) / self.step))
        self.slider.setValue(max(self.slider.minimum(), min(self.slider.maximum(), iv)))
        self._syncing = False

    def value(self):
        return self.spin.value()


# ----------------------------------------------------------------------------
# 主窗口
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


class MainWindow(QMainWindow):
    def __init__(self, auto_demo=False):
        super().__init__()
        self.setWindowTitle("%s %s" % (APP_TITLE, APP_VER))
        self.resize(1380, 880)
        self.setMinimumSize(1100, 740)

        # 共享数据状态
        self.ring = Ring()
        self.names = list(DEFAULT_NAMES)
        self.visible = [self._default_vis(n) for n in self.names]
        self.win_sec = 2.0
        self.fs = 1000.0
        self.time_base = "rate"
        self.paused = False              # True = 示波器 STOP（停止采集），False = RUN
        self._pause_wall_t = 0.0        # 进入暂停时的墙钟时刻（用于恢复时补偿时间轴）
        self.paused_dropped = 0         # 暂停期间被丢弃的采样帧数
        self.frames = 0
        self.errors = 0
        self.log_lines = 0
        self.fps = 0.0
        self.latest = []
        self.recording = False
        self.rec_rows = []
        self.worker = None
        self.connected = False
        self.demo = False
        self.mcu_state = "—"

        # 演示模型状态
        self.demo_phase = 0
        self._demo_t = 0.0
        self._demo_acc = 0.0
        self._demo_last = time.perf_counter()
        self._demo_target_ref = 2.0
        self._demo_base_ref = 0.0
        self._auto_wave = True
        self.demo_run_enabled = True
        self.demo_loop = DemoCurrentLoop(kp=PARAM_SPECS["Kp"][1], ki=PARAM_SPECS["Ki"][1],
                                         r_ohm=0.30, l_h=1e-4, ts_s=1e-4, u_max=12.0)
        self._t0 = time.perf_counter()

        # 阶跃测量状态
        self.last_step_metrics = None
        self._step_timers = []
        self._param_syncing = False
        self._param_rows = {}
        self._last_param_log_t = 0.0

        # 扫频状态
        self.sweep_worker = None
        self.sweep_raw_tc = None
        self.sweep_analysis = None
        self.sweep_theory = None
        self.ref_curve = None
        self.board_sweep_pts = []

        self.settings = QSettings("PMSM", "PMSM_Host")
        self._saved_port = ""
        self._syncing_scroll = False
        self._fps_last_t = time.perf_counter()
        self._fps_last_n = 0
        self.dirty = True
        self._ch_rows = []

        self._build_ui()
        self._apply_qss()
        self._load_settings()
        self._refresh_ports()

        self.t_repaint = QTimer(self)
        self.t_repaint.timeout.connect(self._on_repaint)
        self.t_repaint.start(33)

        self.t_stats = QTimer(self)
        self.t_stats.timeout.connect(self._on_stats)
        self.t_stats.start(500)

        self.t_values = QTimer(self)
        self.t_values.timeout.connect(self._update_channel_values)
        self.t_values.start(120)

        self.t_demo = QTimer(self)
        self.t_demo.timeout.connect(self._on_demo_tick)

        self.log("上位机 v0.3 就绪：支持 JustFloat 二进制 / FireWater 文本混合解析，日志行自动分流不误报。")
        self.log("提示：未接板子时可直接点顶部「演示模式」体验十字线、拖拽游标、参数整定、阶跃指标和 Bode 扫频。")
        if auto_demo:
            QTimer.singleShot(150, self.toggle_demo)

    # ================================================================== UI 构建
    @staticmethod
    def _default_vis(n):
        return not (("bus" in n.lower()) or (n.lower() in ("ia", "ib", "ic")))

    def _card(self, title=None):
        f = QFrame()
        f.setObjectName("card")
        lay = QVBoxLayout(f)
        lay.setContentsMargins(11, 9, 11, 11)
        lay.setSpacing(6)
        if title:
            t = QLabel(title)
            t.setObjectName("cardTitle")
            lay.addWidget(t)
        return f, lay

    def _build_ui(self):
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)
        v.addWidget(self._build_header())

        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_tab_wave(), "实时波形")
        self.tabs.addTab(self._build_tab_step(), "参数与阶跃")
        self.tabs.addTab(self._build_tab_bode(), "频域自验证 Bode")
        v.addWidget(self.tabs, 1)

    def _build_header(self):
        bar = QFrame()
        bar.setObjectName("header")
        bar.setFixedHeight(60)
        h = QHBoxLayout(bar)
        h.setContentsMargins(14, 6, 14, 6)
        h.setSpacing(8)

        logo = QLabel("F427")
        logo.setObjectName("logo")
        logo.setFixedSize(36, 36)
        logo.setAlignment(Qt.AlignCenter)
        h.addWidget(logo)

        tv = QVBoxLayout()
        tv.setSpacing(0)
        t1 = QLabel(APP_TITLE)
        t1.setObjectName("appTitle")
        t2 = QLabel("STM32F427 · 电流环调试与频域分析")
        t2.setObjectName("appSub")
        tv.addWidget(t1)
        tv.addWidget(t2)
        h.addLayout(tv)
        h.addStretch(1)

        self.tlm_fmt_combo = QComboBox()
        self.tlm_fmt_combo.addItem("JustFloat 二进制", 1)
        self.tlm_fmt_combo.addItem("FireWater 文本", 0)
        self.tlm_fmt_combo.setToolTip("切换板端上报格式（连接串口后下发 BIN 1 / BIN 0 命令）")
        self.tlm_fmt_combo.currentIndexChanged.connect(self._on_tlm_fmt_changed)
        h.addWidget(self.tlm_fmt_combo)

        self.tlm_rate_combo = QComboBox()
        for label, ms in (("200 Hz (5ms)", 5), ("500 Hz (2ms)", 2), ("100 Hz (10ms)", 10),
                          ("50 Hz (20ms)", 20), ("1000 Hz (1ms)", 1), ("关闭上报", 0)):
            self.tlm_rate_combo.addItem(label, ms)
        self.tlm_rate_combo.setToolTip("设置板端遥测上报周期（下发 TLM <ms> 命令，0 为关闭）")
        self.tlm_rate_combo.currentIndexChanged.connect(self._on_tlm_rate_changed)
        h.addWidget(self.tlm_rate_combo)

        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(165)
        self.port_combo.setToolTip("串口")
        h.addWidget(self.port_combo)

        btn_refresh = QPushButton("刷新")
        btn_refresh.clicked.connect(self._refresh_ports)
        h.addWidget(btn_refresh)

        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "230400", "460800", "921600", "2000000"])
        self.baud_combo.setToolTip("波特率")
        h.addWidget(self.baud_combo)

        self.btn_conn = QPushButton("连接串口")
        self.btn_conn.setObjectName("primary")
        self.btn_conn.setToolTip("连接所选串口。接线：USART2 PD5(TX)/PD6(RX) 交叉接 USB-TTL，共地")
        self.btn_conn.clicked.connect(self.toggle_connect)
        h.addWidget(self.btn_conn)

        self.dot = QLabel("●")
        self.dot.setStyleSheet("color:#64748b; font-size:14px;")
        h.addWidget(self.dot)
        self.conn_label = QLabel("未连接")
        self.conn_label.setObjectName("muted")
        self.conn_label.setMinimumWidth(50)
        h.addWidget(self.conn_label)

        self.btn_demo = QPushButton("演示模式")
        self.btn_demo.clicked.connect(self.toggle_demo)
        h.addWidget(self.btn_demo)
        h.addSpacing(4)
        return bar

    # ---------------- Tab 1: 实时波形 ----------------
    def _build_tab_wave(self):
        page = QWidget()
        h = QHBoxLayout(page)
        h.setContentsMargins(12, 10, 12, 10)
        h.setSpacing(12)
        h.addWidget(self._build_wave_sidebar())
        h.addLayout(self._build_wave_workspace(), 1)
        return page

    def _build_wave_sidebar(self):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(248)
        side = QWidget()
        scroll.setWidget(side)
        v = QVBoxLayout(side)
        v.setContentsMargins(0, 0, 2, 0)
        v.setSpacing(10)

        c, l = self._card("通道")
        self.names_edit = QLineEdit(",".join(self.names))
        self.names_edit.setToolTip("通道名（按上报顺序，逗号分隔），回车生效")
        self.names_edit.editingFinished.connect(self.apply_names)
        l.addWidget(self.names_edit)
        self.ch_box = QVBoxLayout()
        self.ch_box.setSpacing(2)
        l.addLayout(self.ch_box)
        self._rebuild_channel_list()
        v.addWidget(c)

        c, l = self._card("时基与采样率")
        row = QHBoxLayout()
        row.setSpacing(6)
        self.tb_combo = QComboBox()
        self.tb_combo.addItem("按采样率", "rate")
        self.tb_combo.addItem("按到达时间", "wall")
        self.tb_combo.setToolTip("时间戳来源：按设定采样率等间隔推算，或按电脑到达时刻")
        self.tb_combo.currentIndexChanged.connect(self._on_tb_changed)
        row.addWidget(self.tb_combo, 1)
        self.fs_spin = QSpinBox()
        self.fs_spin.setRange(1, 50000)
        self.fs_spin.setSingleStep(10)
        self.fs_spin.setValue(1000)
        self.fs_spin.setSuffix(" Hz")
        self.fs_spin.setToolTip("时间基准采样率（按采样率时基下生效）")
        self.fs_spin.valueChanged.connect(self._on_fs_changed)
        row.addWidget(self.fs_spin)
        l.addLayout(row)
        v.addWidget(c)

        c, l = self._card("记录与导出")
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
        self.btn_export.clicked.connect(self.export_csv)
        row.addWidget(self.btn_export)
        self.btn_export_ring = QPushButton("导出缓存")
        self.btn_export_ring.setEnabled(False)
        self.btn_export_ring.clicked.connect(self.export_ring_csv)
        row.addWidget(self.btn_export_ring)
        l.addLayout(row)
        self.rec_meta = QLabel("未记录")
        self.rec_meta.setObjectName("muted")
        l.addWidget(self.rec_meta)
        v.addWidget(c)
        v.addStretch(1)
        return scroll

    def _stat_card(self, parent_layout, key, metric=False):
        f = QFrame()
        f.setObjectName("statCard")
        l = QVBoxLayout(f)
        l.setContentsMargins(10, 5, 10, 7)
        l.setSpacing(1)
        k = QLabel(key)
        k.setObjectName("statKey")
        val = QLabel("0")
        val.setObjectName("metricVal" if metric else "statVal")
        if metric:
            val.setStyleSheet("font-size:20px;")
        l.addWidget(k)
        l.addWidget(val)
        parent_layout.addWidget(f, 1)
        return val

    def _build_wave_workspace(self):
        col = QVBoxLayout()
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(8)

        stats = QHBoxLayout()
        stats.setSpacing(8)
        self.stat_fps = self._stat_card(stats, "帧率")
        self.stat_frames = self._stat_card(stats, "已收帧数")
        self.stat_err = self._stat_card(stats, "解析错误")
        self.stat_state = self._stat_card(stats, "MCU 状态")
        self.stat_rec = self._stat_card(stats, "记录行数")
        col.addLayout(stats)

        card = QFrame()
        card.setObjectName("chartCard")
        cv = QVBoxLayout(card)
        cv.setContentsMargins(0, 0, 0, 0)
        cv.setSpacing(0)

        # 单行紧凑工具栏：窗口 / 暂停(STOP) / 十字线与游标 / 游标读数 / 复位与导出
        tools = QWidget()
        tv = QHBoxLayout(tools)
        tv.setContentsMargins(10, 6, 10, 6)
        tv.setSpacing(6)

        lab_win = QLabel("窗口")
        lab_win.setObjectName("muted")
        tv.addWidget(lab_win)
        self.win_combo = QComboBox()
        for s, lab in ((0.01, "0.01 s"), (0.05, "0.05 s"), (0.1, "0.1 s"), (0.2, "0.2 s"),
                       (0.5, "0.5 s"), (1.0, "1 s"), (2.0, "2 s"), (5.0, "5 s"),
                       (10.0, "10 s"), (30.0, "30 s"), (60.0, "1 min"), (300.0, "5 min")):
            self.win_combo.addItem(lab, float(s))
        self.win_combo.setCurrentIndex(self.win_combo.findData(2.0))
        self.win_combo.setToolTip("波形显示时间窗（滚轮缩放范围 2 ms ~ 10 min；缓存可容纳 5 分钟以上数据）")
        self.win_combo.currentIndexChanged.connect(self._on_win_changed)
        self.win_combo.setMinimumWidth(82)
        tv.addWidget(self.win_combo)

        self.btn_pause = QPushButton("暂停")
        self.btn_pause.setObjectName("primary")
        self.btn_pause.clicked.connect(self.toggle_pause)
        tv.addWidget(self.btn_pause)
        self.pill_paused = QLabel("STOP")
        self.pill_paused.setObjectName("pill")
        self.pill_paused.setStyleSheet("color:#facc15; border-color:#5b4a16;")
        self.pill_paused.setVisible(False)
        tv.addWidget(self.pill_paused)
        tv.addSpacing(6)

        self.btn_crosshair = QPushButton("十字线")
        self.btn_crosshair.setCheckable(True)
        self.btn_crosshair.setChecked(True)
        self.btn_crosshair.setToolTip("显示十字状横竖虚线、横轴/纵轴数值标签与通道读数浮框")
        self.btn_crosshair.toggled.connect(self._on_crosshair_toggled)
        tv.addWidget(self.btn_crosshair)

        b_dual = QPushButton("双游标")
        b_dual.setToolTip("立即放置 A、B 两条游标并显示 Δt、1/Δt 与各通道 Δy（把手可直接拖动）")
        b_dual.clicked.connect(self._quick_dual_cursor)
        tv.addWidget(b_dual)

        self.btn_cursor_mode = QPushButton("点选")
        self.btn_cursor_mode.setCheckable(True)
        self.btn_cursor_mode.setToolTip("开启后单击波形直接放置/移动游标；也可直接按住已有游标线拖动")
        self.btn_cursor_mode.toggled.connect(self._on_cursor_mode_toggled)
        tv.addWidget(self.btn_cursor_mode)

        b_clr = QPushButton("清游标")
        b_clr.clicked.connect(self.wave_clear_cursors)
        tv.addWidget(b_clr)
        tv.addStretch(1)

        b_reset = QPushButton("复位")
        b_reset.setToolTip("恢复自动跟随最新、默认时间窗、Y 自动缩放（或直接双击波形图/坐标轴）")
        b_reset.clicked.connect(self.reset_wave_view)
        tv.addWidget(b_reset)
        b_png = QPushButton("导出 PNG")
        b_png.clicked.connect(lambda: self._export_widget_png(self.wave, "pmsm_wave"))
        tv.addWidget(b_png)
        cv.addWidget(tools)

        self.wave = WaveformWidget(self)
        self.wave.hoverInfo.connect(self._on_wave_hover)
        self.wave.measureInfo.connect(self._on_wave_measure)
        self.wave.viewChanged.connect(self._sync_timeline_from_wave)
        cv.addWidget(self.wave, 1)

        # 十字线读数条（在波形正下方，接近示波器习惯）
        rd_bar = QWidget()
        rh = QHBoxLayout(rd_bar)
        rh.setContentsMargins(12, 1, 12, 1)
        self.readout = QLabel(WaveformWidget.HINT_TEXT)
        self.readout.setObjectName("readout")
        self.readout.setWordWrap(False)
        rh.addWidget(self.readout)
        rh.addStretch(1)
        self.measure_label = QLabel("游标：点「双游标」或开「点选」")
        self.measure_label.setObjectName("measure")
        self.measure_label.setWordWrap(False)
        rh.addWidget(self.measure_label)
        cv.addWidget(rd_bar)

        # VOFA+ 风格历史时间轴
        tl_bar = QWidget()
        tl = QHBoxLayout(tl_bar)
        tl.setContentsMargins(12, 2, 12, 8)
        tl.setSpacing(8)
        self.btn_latest = QPushButton("回到最新")
        self.btn_latest.setToolTip("恢复采集并自动跟随最新数据（退出停止状态）")
        self.btn_latest.clicked.connect(self.resume_live)
        tl.addWidget(self.btn_latest)
        self.timeline = QScrollBar(Qt.Horizontal)
        self.timeline.setRange(0, 10000)
        self.timeline.setValue(10000)
        self.timeline.setSingleStep(50)
        self.timeline.setPageStep(1000)
        self.timeline.setToolTip("左右拖动查看历史波形（只移动视图，不改变采集/停止状态；运行中拉到最右恢复实时跟随，STOP 下保持停止）")
        self.timeline.valueChanged.connect(self._on_timeline_scroll)
        tl.addWidget(self.timeline, 1)
        self.tl_label = QLabel("t = —")
        self.tl_label.setObjectName("muted")
        self.tl_label.setMinimumWidth(168)
        self.tl_label.setToolTip("当前视窗相对零点的时间范围（秒）：0 为参考零点（实时末端或 STOP 时刻），负数表示过去")
        tl.addWidget(self.tl_label)
        cv.addWidget(tl_bar)

        col.addWidget(card, 1)
        col.addLayout(self._build_command_area())
        return col

    def _build_command_area(self):
        lay = QVBoxLayout()
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)
        card = QFrame()
        card.setObjectName("cmdCard")
        cv = QVBoxLayout(card)
        cv.setContentsMargins(12, 7, 12, 9)
        cv.setSpacing(6)
        row = QHBoxLayout()
        row.setSpacing(6)
        self.cmd_edit = CommandEdit()
        self.cmd_edit.setPlaceholderText("下发命令，回车发送，↑/↓ 历史。例如：SET Kp 0.35 / PING / START / IQREF 2.0 / GET PARAM")
        self.cmd_edit.returnPressed.connect(self._send_from_edit)
        row.addWidget(self.cmd_edit, 1)
        b = QPushButton("发送")
        b.setObjectName("primary")
        b.clicked.connect(self._send_from_edit)
        row.addWidget(b)
        for txt in ("PING", "START", "STOP", "GET PARAM"):
            b = QPushButton(txt)
            b.clicked.connect(lambda checked=False, t=txt: self.send_command(t))
            row.addWidget(b)
        cv.addLayout(row)
        self.log_box = QPlainTextEdit()
        self.log_box.setObjectName("log")
        self.log_box.setReadOnly(True)
        self.log_box.document().setMaximumBlockCount(500)
        self.log_box.setFixedHeight(78)
        cv.addWidget(self.log_box)
        lay.addWidget(card)
        return lay

    # ---------------- Tab 2: 参数与阶跃 ----------------
    def _build_tab_step(self):
        page = QWidget()
        h = QHBoxLayout(page)
        h.setContentsMargins(12, 10, 12, 10)
        h.setSpacing(12)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(336)
        side = QWidget()
        scroll.setWidget(side)
        sv = QVBoxLayout(side)
        sv.setContentsMargins(0, 0, 2, 0)
        sv.setSpacing(10)

        c, l = self._card("电流环 PI 与限幅参数（SrvParam）")
        specs_ui = [
            ("Kp", 0.0, 10.0, 0.5027, 0.005, 4, ""),
            ("Ki", 0.0, 10000.0, 1508.0, 10.0, 1, ""),
            ("Kpd", 0.0, 10.0, 0.5027, 0.005, 4, ""),
            ("Kid", 0.0, 10000.0, 1508.0, 10.0, 1, ""),
            ("Ilim", 0.5, 25.0, 10.0, 0.1, 2, " A"),
        ]
        for key, vmin, vmax, dflt, step, dec, suf in specs_ui:
            row = ParamRow(PARAM_SPECS[key][0], vmin, vmax, dflt, step, dec, suf)
            self._param_rows[key] = row
            l.addWidget(row)

        r1 = QHBoxLayout()
        b_apply = QPushButton("下发参数 (SET)")
        b_apply.setObjectName("primary")
        b_apply.clicked.connect(self.apply_params)
        r1.addWidget(b_apply)
        b_get = QPushButton("读取 (GET)")
        b_get.setToolTip("发送 GET PARAM 读取板端当前生效参数")
        b_get.clicked.connect(lambda: self.send_command("GET PARAM"))
        r1.addWidget(b_get)
        l.addLayout(r1)
        b_def = QPushButton("恢复默认显示")
        b_def.setToolTip("只恢复面板默认显示值，不下发到 MCU")
        b_def.clicked.connect(self.reset_param_panel)
        l.addWidget(b_def)
        sv.addWidget(c)

        c, l = self._card("阶跃响应自动测量")
        row = QHBoxLayout()
        lab = QLabel("测量通道")
        lab.setObjectName("muted")
        row.addWidget(lab)
        self.step_ch_combo = QComboBox()
        self._refresh_step_ch_combo()
        row.addWidget(self.step_ch_combo, 1)
        l.addLayout(row)

        self.step_base = self._simple_spin(l, "阶跃前给定 base", -20.0, 20.0, 0.0, 0.5, " A", dec=2)
        self.step_target = self._simple_spin(l, "阶跃目标值 ref", -20.0, 20.0, 2.0, 0.5, " A", dec=2)
        self.step_dur = self._simple_spin(l, "阶跃后观察时长", 2.0, 20000.0, 15.0, 5.0, " ms", dec=1)

        self.chk_auto_start = QCheckBox("阶跃前自动发 START（慎用）")
        self.chk_auto_start.setToolTip("真实功率级电机慎用：下发 IQREF 前先自动发送 START 开 PWM")
        self.chk_auto_start.setChecked(False)
        l.addWidget(self.chk_auto_start)
        self.chk_auto_wave = QCheckBox("演示：自动方波激励")
        self.chk_auto_wave.setToolTip("演示模式下给参考自动注入 1 Hz 方波（手动阶跃测试时自动关闭）")
        self.chk_auto_wave.setChecked(True)
        self.chk_auto_wave.toggled.connect(self._on_auto_wave_toggled)
        l.addWidget(self.chk_auto_wave)
        self.chk_overlay_ref = QCheckBox("叠加 iq_ref 曲线")
        self.chk_overlay_ref.setChecked(True)
        self.chk_overlay_ref.toggled.connect(self._update_step_ch_sel)
        l.addWidget(self.chk_overlay_ref)

        b_step = QPushButton("下发阶跃并测量")
        b_step.setObjectName("primary")
        b_step.clicked.connect(self.start_step_test)
        l.addWidget(b_step)
        b_buf = QPushButton("分析当前波形窗口")
        b_buf.setToolTip("对实时波形页当前可见时间窗内的波形做阶跃指标提取，不下发任何命令")
        b_buf.clicked.connect(self.analyze_visible_step)
        l.addWidget(b_buf)
        r2 = QHBoxLayout()
        b_exp_m = QPushButton("导出指标 CSV")
        b_exp_m.clicked.connect(self.export_step_metrics)
        r2.addWidget(b_exp_m)
        b_exp_c = QPushButton("导出曲线 CSV")
        b_exp_c.clicked.connect(self.export_step_curve)
        r2.addWidget(b_exp_c)
        l.addLayout(r2)
        b_png_s = QPushButton("导出阶跃图 PNG")
        b_png_s.clicked.connect(lambda: self._export_widget_png(self.step_wave, "pmsm_step"))
        l.addWidget(b_png_s)
        sv.addWidget(c)
        sv.addStretch(1)
        h.addWidget(scroll)

        # 右侧：指标卡 + 详细数值 + 专属阶跃波形
        right = QVBoxLayout()
        right.setSpacing(10)

        mgrid = QGridLayout()
        mgrid.setSpacing(8)
        self.m_cards = {}
        for idx, (key, title) in enumerate((
            ("overshoot", "超调量 σ (%)"),
            ("tr", "上升时间 tr (10→90%, ms)"),
            ("ts", "调节时间 ts (±2%, ms)"),
            ("tp", "峰值时间 tp (ms)"),
            ("ess", "稳态误差 ess (A)"),
            ("ripple", "稳态纹波峰峰值 (A)"),
        )):
            r, ccol = divmod(idx, 3)
            lbl = self._metric_card(mgrid, r, ccol, key, title)
            self.m_cards[key] = lbl
        right.addLayout(mgrid)

        self.step_detail = QLabel("尚未测量阶跃。点「下发阶跃并测量」开始；右侧图平时实时跟随，测完后定格在阶跃窗口（0 = 阶跃时刻 t0）。")
        self.step_detail.setObjectName("hint")
        self.step_detail.setWordWrap(True)
        right.addWidget(self.step_detail)

        scard = QFrame()
        scard.setObjectName("chartCard")
        scv = QVBoxLayout(scard)
        scv.setContentsMargins(0, 0, 0, 0)
        scv.setSpacing(0)
        sh = QHBoxLayout()
        sh.setContentsMargins(12, 6, 12, 4)
        stl = QLabel("阶跃响应波形")
        stl.setObjectName("cardTitle")
        sh.addWidget(stl)
        sh.addStretch(1)
        b_fit = QPushButton("最近阶跃")
        b_fit.setToolTip("重新定格并缩放显示最近一次阶跃窗口（0 = 阶跃时刻 t0）")
        b_fit.clicked.connect(self._refit_step_wave)
        sh.addWidget(b_fit)
        b_rst = QPushButton("实时跟随")
        b_rst.setToolTip("解除定格，恢复实时滚动显示当前数据（双击波形图也可恢复）")
        b_rst.clicked.connect(lambda: self.resume_step_live())
        sh.addWidget(b_rst)
        scv.addLayout(sh)
        self.step_wave = WaveformWidget(self)
        self.step_wave.stop_on_pan = False   # 阶跃专图平移/拖零线只改本地视图，绝不暂停主采集或卡死刷新
        self.step_wave.relative_time = True
        self.step_wave.view_span = 2.0
        self.step_wave.default_span = 2.0
        self.step_wave.only_channel = 1
        self.step_wave.extra_channel = 0
        scv.addWidget(self.step_wave, 1)
        right.addWidget(scard, 1)
        h.addLayout(right, 1)
        return page

    def _simple_spin(self, parent_lay, label, vmin, vmax, dflt, step, suffix, dec=2):
        row = QHBoxLayout()
        lab = QLabel(label)
        lab.setObjectName("muted")
        row.addWidget(lab)
        sp = QDoubleSpinBox()
        sp.setRange(vmin, vmax)
        sp.setSingleStep(step)
        sp.setDecimals(dec)
        sp.setValue(dflt)
        sp.setSuffix(suffix)
        row.addWidget(sp, 1)
        parent_lay.addLayout(row)
        return sp

    def _metric_card(self, grid, r, c, key, title):
        f = QFrame()
        f.setObjectName("statCard")
        l = QVBoxLayout(f)
        l.setContentsMargins(12, 6, 12, 8)
        l.setSpacing(1)
        k = QLabel(title)
        k.setObjectName("statKey")
        v = QLabel("—")
        v.setObjectName("metricVal")
        l.addWidget(k)
        l.addWidget(v)
        grid.addWidget(f, r, c)
        return v

    def _refresh_step_ch_combo(self):
        if not hasattr(self, "step_ch_combo"):
            return
        cur = self.step_ch_combo.currentText() if self.step_ch_combo.count() else "iq"
        self.step_ch_combo.clear()
        for i, nm in enumerate(self.names):
            self.step_ch_combo.addItem(nm, i)
        idx = self.step_ch_combo.findText(cur) if cur else -1
        if idx < 0:
            idx = self.step_ch_combo.findText("iq")
        self.step_ch_combo.setCurrentIndex(idx if idx >= 0 else 0)

    def _update_step_ch_sel(self):
        ch_idx = self.step_ch_combo.currentData()
        if ch_idx is None:
            ch_idx = 1
        self.step_wave.only_channel = int(ch_idx)
        self.step_wave.extra_channel = 0 if (self.chk_overlay_ref.isChecked() and int(ch_idx) != 0) else None
        self.step_wave.update()

    # ---------------- Tab 3: 频域自验证 Bode ----------------
    def _build_tab_bode(self):
        page = QWidget()
        h = QHBoxLayout(page)
        h.setContentsMargins(12, 10, 12, 10)
        h.setSpacing(12)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFixedWidth(320)
        side = QWidget()
        scroll.setWidget(side)
        sv = QVBoxLayout(side)
        sv.setContentsMargins(0, 0, 2, 0)
        sv.setSpacing(10)

        c, l = self._card("扫频参数与执行")
        r_f = QHBoxLayout()
        r_f.addWidget(self._lbl_muted("f0 (Hz)"))
        self.b_f0 = self._mini_dspin(0.2, 5000.0, 50.0, dec=1)
        self.b_f1 = self._mini_dspin(0.5, 8000.0, 2000.0, dec=1)
        r_f.addWidget(self.b_f0, 1)
        r_f.addWidget(self._lbl_muted("f1"))
        r_f.addWidget(self.b_f1, 1)
        l.addLayout(r_f)

        self.b_n = self._simple_spin(l, "频点数 N（对数均分）", 4, 80, 17, 1, "", dec=0)
        self.b_amp = self._simple_spin(l, "注入幅值 A (A)", 0.005, 5.0, 0.1, 0.01, " A", dec=3)
        self.b_mcyc = self._simple_spin(l, "DFT 周期数 M", 2, 30, 10, 1, "", dec=0)
        self.b_settle = self._simple_spin(l, "每点稳定时间", 2.0, 500.0, 15.0, 5.0, " ms", dec=1)

        # 预设基线按钮
        rp = QHBoxLayout()
        b_pre1 = QPushButton("仿真基线 50~2k")
        b_pre1.clicked.connect(self._preset_sim_baseline)
        rp.addWidget(b_pre1)
        b_pre2 = QPushButton("MCU 默认 20~3k")
        b_pre2.clicked.connect(self._preset_mcu_baseline)
        rp.addWidget(b_pre2)
        l.addLayout(rp)

        # 模型与控制器参数（用于演示模型与解析曲线）
        l.addWidget(self._lbl_muted("模型参数（用于演示扫频与解析曲线）"))
        self.b_kp = self._simple_spin(l, "Kp", 0.0, 50.0, 0.5027, 0.05, "", dec=4)
        self.b_ki = self._simple_spin(l, "Ki", 0.0, 50000.0, 1508.0, 50.0, "", dec=1)
        self.b_r = self._simple_spin(l, "电阻 R (Ω)", 0.02, 50.0, 0.30, 0.05, " Ω", dec=3)
        self.b_l_uh = self._simple_spin(l, "电感 L (µH)", 5.0, 50000.0, 100.0, 10.0, " µH", dec=1)
        b_sync_pi = QPushButton("同步参数页 Kp/Ki")
        b_sync_pi.clicked.connect(self._sync_bode_pi_from_step_tab)
        l.addWidget(b_sync_pi)

        self.b_progress = QProgressBar()
        self.b_progress.setRange(0, 100)
        self.b_progress.setValue(0)
        l.addWidget(self.b_progress)

        self.btn_sweep_sim = QPushButton("演示模型 DFT 扫频（无需硬件）")
        self.btn_sweep_sim.setObjectName("primary")
        self.btn_sweep_sim.clicked.connect(self.run_demo_sweep)
        l.addWidget(self.btn_sweep_sim)
        self.btn_sweep_cancel = QPushButton("取消扫频")
        self.btn_sweep_cancel.setEnabled(False)
        self.btn_sweep_cancel.clicked.connect(self.cancel_demo_sweep)
        l.addWidget(self.btn_sweep_cancel)

        self.btn_sweep_mcu = QPushButton("下发板载扫频 (SWEEP START)")
        self.btn_sweep_mcu.setToolTip("向 MCU 下发 SWEEP START f0 f1 amp cycles。注意：板载扫频注入/DFT 在 P4 接入，当前板端若未实现会回 ERR。")
        self.btn_sweep_mcu.clicked.connect(self.start_board_sweep)
        l.addWidget(self.btn_sweep_mcu)

        r_c = QHBoxLayout()
        b_imp = QPushButton("导入频响 CSV")
        b_imp.clicked.connect(self.import_frf_csv_dialog)
        r_c.addWidget(b_imp)
        b_exp = QPushButton("导出频响 CSV")
        b_exp.clicked.connect(self.export_frf_csv)
        r_c.addWidget(b_exp)
        l.addLayout(r_c)
        b_ref = QPushButton("叠加参考 CSV 曲线（如仿真 sweep_dft.csv）")
        b_ref.clicked.connect(self.import_ref_csv_dialog)
        l.addWidget(b_ref)
        b_clr_ref = QPushButton("清除参考叠加")
        b_clr_ref.clicked.connect(self._clear_ref_curve)
        l.addWidget(b_clr_ref)
        sv.addWidget(c)

        c, l = self._card("显示与理论对照")
        row = QHBoxLayout()
        row.addWidget(self._lbl_muted("曲线视图"))
        self.b_mode_combo = QComboBox()
        self.b_mode_combo.addItem("开环 L（看 PM / GM）", "L")
        self.b_mode_combo.addItem("闭环 T（看 -3dB 带宽）", "T")
        self.b_mode_combo.addItem("四通道 S / T / CS / PS", "S4")
        self.b_mode_combo.currentIndexChanged.connect(self._refresh_bode)
        row.addWidget(self.b_mode_combo, 1)
        l.addLayout(row)

        self.b_show_theory = QCheckBox("叠加解析模型曲线（黄色虚线）")
        self.b_show_theory.setChecked(True)
        self.b_show_theory.toggled.connect(self._refresh_bode)
        l.addWidget(self.b_show_theory)

        self.b_derot = self._simple_spin(l, "去旋转延时补偿 (Ts)", -10.0, 10.0, 0.0, 0.1, " Ts", dec=2)
        self.b_derot.valueChanged.connect(self._reanalyze_stored_sweep)

        self.b_png = QPushButton("导出 Bode 图 PNG（论文插图）")
        self.b_png.clicked.connect(lambda: self._export_widget_png(self.bode, "pmsm_bode"))
        l.addWidget(self.b_png)
        sv.addWidget(c)
        sv.addStretch(1)
        h.addWidget(scroll)

        # 右侧：指标卡 + Bode 图
        right = QVBoxLayout()
        right.setSpacing(10)
        mgrid = QGridLayout()
        mgrid.setSpacing(8)
        self.bm_cards = {}
        for idx, (key, title) in enumerate((
            ("bw", "闭环 -3dB 带宽 (Hz)"),
            ("pm", "相位裕度 PM (°)"),
            ("gm", "增益裕度 GM (dB)"),
            ("fc", "开环截止频率 fc (Hz)"),
            ("tau", "等效延时 τ (单位 Ts)"),
            ("ms", "灵敏度峰值 Ms / Mt"),
        )):
            r, ccol = divmod(idx, 3)
            lbl = self._metric_card(mgrid, r, ccol, key, title)
            lbl.setStyleSheet("font-size:20px;")
            self.bm_cards[key] = lbl
        right.addLayout(mgrid)

        bcard = QFrame()
        bcard.setObjectName("chartCard")
        bv = QVBoxLayout(bcard)
        bv.setContentsMargins(0, 0, 0, 0)
        bv.setSpacing(0)
        self.bode = BodeWidget()
        self.bode.hoverInfo.connect(lambda s: self.bode_readout.setText(s or self._bode_default_hint()))
        bv.addWidget(self.bode, 1)
        bb = QWidget()
        bh = QHBoxLayout(bb)
        bh.setContentsMargins(12, 2, 12, 8)
        self.bode_readout = QLabel(self._bode_default_hint())
        self.bode_readout.setObjectName("readout")
        bh.addWidget(self.bode_readout, 1)
        bv.addWidget(bb)
        right.addWidget(bcard, 1)

        self.bode_note = QLabel("公式：由实测闭环 T 反推 L = T/(1−T)；S=1−T，CS=C·(1−T)，PS=T/C；多交越时 PM/GM 取最差值。")
        self.bode_note.setObjectName("hint")
        self.bode_note.setWordWrap(True)
        right.addWidget(self.bode_note)
        h.addLayout(right, 1)
        return page

    @staticmethod
    def _lbl_muted(text):
        l = QLabel(text)
        l.setObjectName("muted")
        return l

    def _mini_dspin(self, vmin, vmax, val, dec=1):
        s = QDoubleSpinBox()
        s.setRange(vmin, vmax)
        s.setDecimals(dec)
        s.setValue(val)
        return s

    def _bode_default_hint(self):
        return "鼠标移入 Bode 图显示十字虚线与频点读数 · 蓝/绿实线带圆点为实测/演示扫频结果，黄色虚线为解析模型"

    # ================================================================== 通道与数据
    def apply_names(self):
        old = self.names
        new = parse_names(self.names_edit.text())
        self.names = new
        self.visible = [self.visible[i] if i < len(old) and i < len(self.visible)
                        else self._default_vis(n) for i, n in enumerate(new)]
        self._rebuild_channel_list()
        self.dirty = True

    def _rebuild_channel_list(self):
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
            val.setFixedWidth(62)
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            h.addWidget(cb)
            h.addWidget(sw)
            h.addWidget(name, 1)
            h.addWidget(val)
            self.ch_box.addWidget(row)
            self._ch_rows.append((cb, row, name, val))
        self._refresh_step_ch_combo()
        self._update_channel_values()

    def _on_ch_toggle(self, idx, checked):
        if idx < len(self.visible):
            self.visible[idx] = checked
            if idx < len(self._ch_rows):
                self._ch_rows[idx][2].setStyleSheet("color:#e6edf3;" if checked else "color:#64748b;")
            self.wave.update()
            self.dirty = True

    def _update_channel_values(self):
        for i, (cb, row, name, val) in enumerate(self._ch_rows):
            x = self.latest[i] if i < len(self.latest) else None
            txt = fmt_num(x) if x is not None else "—"
            if val.text() != txt:
                val.setText(txt)

    def push_frame(self, vals, t_override=None):
        if self.paused:
            # 示波器 STOP：停止采集。新到采样直接丢弃，不写环形缓冲、不更新数值、不进记录。
            # 串口字节仍由解析线程照常读取分帧（日志/参数/PONG 照常处理），不会堵串口或失步。
            self.paused_dropped += 1
            return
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

    def _on_parser_events(self, events):
        for kind, payload in events:
            self.handle_event(kind, payload)
        self.dirty = True

    def handle_event(self, kind, payload):
        if kind == "vals":
            self.push_frame(payload)
        elif kind == "named":
            idx = {n: i for i, n in enumerate(self.names)}
            changed = False
            for k in payload:
                if k not in idx:
                    idx[k] = len(self.names)
                    self.names.append(k)
                    self.visible.append(self._default_vis(k))
                    changed = True
            if changed:
                self.names_edit.setText(",".join(self.names))
                self._rebuild_channel_list()
            n = max(idx[k] for k in payload) + 1
            vals = [float("nan")] * n
            for k, v in payload.items():
                vals[idx[k]] = v
            self.push_frame(vals)
        elif kind == "log":
            # 状态行同步更新 MCU 状态，不进错误计数
            m = re.search(r"\bstate=([A-Za-z_]+)", payload)
            if m:
                self._set_mcu_state(m.group(1))
            cls = "er" if payload.upper().startswith("ERR") else "rx"
            self.log(payload, cls)
            self.log_lines += 1
        elif kind == "param":
            self._apply_param_dict(payload)
        elif kind == "pong":
            st = payload.get("state")
            if st:
                self._set_mcu_state(st)
            self.log("RX PONG " + " ".join("%s=%s" % (k, v) for k, v in payload.items()), "rx")
        elif kind == "sweep":
            f = payload.get("f")
            if f is not None:
                self.board_sweep_pts.append(payload)
        elif kind == "sweep_status":
            self.log(payload, "rx")
        elif kind == "error":
            self.errors += 1
            self.log("无法解析的数据行：" + str(payload)[:100], "er")

    def _set_mcu_state(self, st):
        self.mcu_state = st
        self.stat_state.setText(st)
        color = {"IDLE": "#4ade80", "CLOSED_LOOP": "#38bdf8", "FAULT": "#f87171"}.get(st, "#e6edf3")
        self.stat_state.setStyleSheet("color:%s;" % color)

    def handle_line(self, line):
        """保留字符串行入口（兼容旧测试/脚本）。"""
        kind, payload = classify_line(line)
        self.handle_event(kind, payload)

    # ================================================================== 参数面板逻辑
    def apply_params(self):
        vals = {k: r.value() for k, r in self._param_rows.items()}
        # 同步更新演示模型参数，保证演示模式立即响应
        self.demo_loop.kp = vals["Kp"]
        self.demo_loop.ki = vals["Ki"]
        self.demo_loop.u_max = max(1.0, 24.0 * 0.5)
        for k in ("Kp", "Ki", "Kpd", "Kid", "Ilim"):
            self.send_command("SET %s %s" % (k, fmt_param(vals[k])), echo_demo=False)
        if self.demo or not self.connected:
            self.log("演示/本地参数已应用：Kp=%s Ki=%s Ilim=%s（模型闭环增益实时生效）"
                     % (fmt_param(vals["Kp"]), fmt_param(vals["Ki"]), fmt_param(vals["Ilim"])), "rx")
            self._apply_param_dict(vals)
        else:
            self.send_command("GET PARAM", echo_demo=False)

    def reset_param_panel(self):
        defaults = {"Kp": 0.5027, "Ki": 1508.0, "Kpd": 0.5027, "Kid": 1508.0, "Ilim": 10.0}
        for k, v in defaults.items():
            self._param_rows[k].set_value(v)
        self.log("参数面板已恢复默认显示值（尚未下发到 MCU）")

    def _apply_param_dict(self, d):
        self._param_syncing = True
        try:
            for k, row in self._param_rows.items():
                if k in d and math.isfinite(d[k]):
                    row.set_value(d[k])
            # 参数页修改 Kp/Ki 时同步演示模型增益，方便立即阶跃观察
            if "Kp" in d and "Kp" in self._param_rows:
                self.demo_loop.kp = self._param_rows["Kp"].value()
            if "Ki" in d and "Ki" in self._param_rows:
                self.demo_loop.ki = self._param_rows["Ki"].value()
        finally:
            self._param_syncing = False
        now = time.time()
        if now - self._last_param_log_t > 1.0:
            self._last_param_log_t = now
            self.log("参数回执：" + "  ".join("%s=%s" % (k, fmt_param(v)) for k, v in sorted(d.items())), "rx")

    # ================================================================== 阶跃测量
    def start_step_test(self):
        base = self.step_base.value()
        ref = self.step_target.value()
        dur_ms = self.step_dur.value()
        if abs(ref - base) < 1e-4:
            QMessageBox.information(self, "提示", "阶跃目标值与初始给定太接近，请调大阶跃幅度。")
            return
        if not self.connected and not self.demo:
            self.toggle_demo()
            self.log("未连接硬件，已自动进入演示模式执行阶跃测试。")
        if self.paused:
            # 停止采集状态下无法采到阶跃响应，自动恢复实时采集
            self.resume_live()
            self.log("当前处于停止采集 (STOP) 状态，已自动恢复采集以执行阶跃测试。")

        ch_idx = self.step_ch_combo.currentData()
        self._step_pending_ch = int(ch_idx) if ch_idx is not None else 1
        self._step_pending_ref = ref
        self._step_dur_s = dur_ms / 1000.0
        self._update_step_ch_sel()

        # 取消上一轮的定时器链
        for t in self._step_timers:
            t.stop()
            t.deleteLater()
        self._step_timers = []

        # 第 1 步：先施加基线给定，稳定 220ms 后施加阶跃；测试期间阶跃图实时跟随显示过程
        self._auto_wave = False
        self.chk_auto_wave.setChecked(False)
        self.resume_step_live(span=min(10.0, max(0.05, dur_ms / 1000.0 * 4.0)))
        self._set_demo_ref(base)
        if self.connected and not self.demo:
            self.send_command("IQREF %s" % fmt_param(base))
        if self.chk_auto_start.isChecked() and not self.demo:
            self.send_command("START")

        def _do_step():
            t_mark = self.ring.last_time()
            self._step_t_mark = t_mark
            self._set_demo_ref(ref)
            if self.connected and not self.demo:
                self.send_command("IQREF %s" % fmt_param(ref))
            self.log("阶跃已施加：base=%g A → ref=%g A，t≈%.3f s，观察 %.0f ms"
                     % (base, ref, t_mark, dur_ms))

            t2 = QTimer(self)
            t2.setSingleShot(True)
            t2.timeout.connect(self._finish_step_measure)
            t2.start(int(dur_ms + 80))
            self._step_timers.append(t2)

        t1 = QTimer(self)
        t1.setSingleShot(True)
        t1.timeout.connect(_do_step)
        t1.start(220)
        self._step_timers.append(t1)

    def _set_demo_ref(self, val):
        self._demo_target_ref = float(val)

    def _on_auto_wave_toggled(self, checked):
        self._auto_wave = bool(checked)

    def _finish_step_measure(self):
        t_mark = getattr(self, "_step_t_mark", self.ring.last_time())
        dur_s = self._step_dur_s
        ch_idx = self._step_pending_ch
        lo = t_mark - max(0.002, 0.15 * dur_s)
        hi = t_mark + max(0.01, dur_s)
        ts, ys = self.ring.slice(lo, hi, ch_idx)
        # 若点数不足（例如刚清空缓存），退化为末尾一段
        if len(ts) < 20 and len(self.ring) > 30:
            ts = self.ring.t[-min(len(self.ring), 2000):]
            ys = self.ring.ch[ch_idx][-len(ts):] if ch_idx < len(self.ring.ch) else []
            m = compute_step_metrics(ts, ys, target=self._step_pending_ref)
        else:
            m = compute_step_metrics(
                ts, ys, target=self._step_pending_ref,
                t0_search=(t_mark - 0.03, t_mark + max(0.01, min(0.25, 0.5 * dur_s))),
            )
        self._present_step_metrics(m, ch_idx, lo, hi, ts, ys)

    def analyze_visible_step(self):
        ch_idx = self.step_ch_combo.currentData()
        ch_idx = int(ch_idx) if ch_idx is not None else 1
        tv = self.wave._time_view()
        if tv is None:
            QMessageBox.information(self, "提示", "波形缓存为空，请先在演示模式或串口下采集一些数据。")
            return
        t_start, t_end = tv
        ts, ys = self.ring.slice(t_start, t_end, ch_idx)
        m = compute_step_metrics(ts, ys, target=None)
        self._present_step_metrics(m, ch_idx, t_start, t_end, ts, ys)
        self.tabs.setCurrentIndex(1)

    @staticmethod
    def _step_disp_range(m):
        """阶跃图定格显示范围：围绕超调峰值与调节时间收紧窗口，突出瞬态细节（0 = t0）。"""
        t0 = m["t0"]
        ts_v = m.get("ts", float("nan"))
        tp_v = m.get("tp", 0.0)
        if ts_v is not None and math.isfinite(ts_v) and ts_v > 0:
            t_end_rel = ts_v * 1.35
        else:
            t_end_rel = max(tp_v, m.get("tr", 0.0) or 0.0, 0.001) * 2.5
        t_end_rel = max(t_end_rel, 0.002)
        pre = max(0.20 * t_end_rel, 0.0002)
        return t0 - pre, t0 + t_end_rel

    def _present_step_metrics(self, m, ch_idx, t_lo, t_hi, ts, ys):
        self.last_step_metrics = m
        self._update_step_ch_sel()
        if not m.get("ok"):
            for k in self.m_cards:
                self.m_cards[k].setText("—")
            self.step_detail.setText("未能计算阶跃指标：" + m.get("reason", "未知原因"))
            self.resume_step_live()   # 未测到阶跃时保持实时滚动，方便直接观察原因
            self.log("阶跃测量未完成：" + m.get("reason", ""), "er")
            return

        def fmt_ms(v):
            return ("%.3f" % (v * 1000.0)) if v is not None and math.isfinite(v) else ">观察窗"

        self.m_cards["overshoot"].setText("%.2f %%" % m["overshoot"])
        self.m_cards["tr"].setText(fmt_ms(m["tr"]))
        self.m_cards["ts"].setText(fmt_ms(m["ts"]))
        self.m_cards["tp"].setText(fmt_ms(m["tp"]))
        self.m_cards["ess"].setText(("%.4f" % m["ess"]) if math.isfinite(m["ess"]) else "—")
        self.m_cards["ripple"].setText("%.4f" % m["ripple_pp"])

        detail_txt = (
            "t0 = %.4f s（横轴零点 0）· y0 = %.4f · yss = %.4f · 峰值 = %.4f (tp=%.2f ms)\n"
            "±2%% 带 [%.4f, %.4f] · Δy = %+.4f"
            % (m["t0"], m["y0"], m["yss"], m["ext"], m["tp"] * 1000.0,
               m["band_lo"], m["band_hi"], m["delta"])
        )
        if len(ts) >= 2 and ts[-1] > ts[0]:
            dt_med = (ts[-1] - ts[0]) / (len(ts) - 1)
            detail_txt += "\n采样间隔 Δt ≈ %.3f ms（≈ %.0f Hz）" % (dt_med * 1000.0, 1.0 / dt_med)
            if math.isfinite(m["tr"]) and m["tr"] < 4.0 * dt_med:
                detail_txt += "  ⚠ 采样间隔相对 tr 偏粗，tr/超调可能低估，建议提高上报采样率！"
        self.step_detail.setText(detail_txt)

        # 定格在阶跃瞬态窗口，横轴 0 直接对应阶跃发生时刻 t0（负值为阶跃前基线）
        disp_lo, disp_hi = self._step_disp_range(m)
        self.step_wave.step_overlay = m
        self.step_wave.zero_t = m["t0"]
        self.step_wave.view_span = max(0.0005, disp_hi - disp_lo)
        self.step_wave.view_end_fixed = disp_hi
        self.step_wave.follow_live = False
        self.step_wave.paused = True
        self.step_wave.view_end_offset = 0.0
        self.step_wave.y_fixed = None
        self.step_wave.y_mag = 1.0
        self.step_wave.y_sm = None
        self.step_wave.update()
        self._log_step_metrics(m)
        self.tabs.setCurrentIndex(1)

    def _log_step_metrics(self, m):
        ts_str = ("%.3f ms" % (m["ts"] * 1000.0)) if math.isfinite(m["ts"]) else "未稳定"
        self.log("阶跃指标：σ=%.2f%%，tr(10-90)=%.3f ms，ts(±2%%)=%s，ess=%s，纹波=%.4f"
                 % (m["overshoot"], m["tr"] * 1000.0 if math.isfinite(m["tr"]) else float("nan"),
                    ts_str, ("%.4f" % m["ess"]) if math.isfinite(m["ess"]) else "—", m["ripple_pp"]), "rx")

    def resume_step_live(self, span=None):
        """阶跃专图恢复实时跟随并完整复位视图：清定格指标、回到实时时间窗与自动 Y，绝不停主采集/演示。"""
        if isinstance(span, bool):   # 防呆：Qt clicked 信号的 bool 参数不能当 span 用
            span = None
        sw = self.step_wave
        sw.step_overlay = None
        sw.reset_scale()             # y_fixed / y_sm / y_mag / _y_view 一并清空，恢复干净自动 Y
        # span 仅用于本次（如阶跃测量过程临时窗口），不覆盖 default_span
        sw.view_span = max(MIN_VIEW_SPAN, float(span)) if span is not None else float(sw.default_span)
        sw.set_follow_latest()       # 同时清零 view_end_offset，紫色零线回到最右端
        sw.update()

    def _refit_step_wave(self):
        if self.last_step_metrics and self.last_step_metrics.get("ok"):
            m = self.last_step_metrics
            lo, hi = self._step_disp_range(m)
            self.step_wave.reset_scale()
            self.step_wave.zero_t = m["t0"]
            self.step_wave.step_overlay = m
            self.step_wave.view_end_offset = 0.0
            self.step_wave.set_view_window(hi, hi - lo)
            self.step_wave.update()

    def export_step_metrics(self):
        m = self.last_step_metrics
        if not m or not m.get("ok"):
            QMessageBox.information(self, "提示", "当前还没有已完成的阶跃指标可导出。")
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出阶跃指标 CSV",
                                              time.strftime("step_metrics_%Y%m%d_%H%M%S.csv"),
                                              "CSV 文件 (*.csv)")
        if not path:
            return
        keys = ["t0", "y0", "yss", "delta", "overshoot", "tr", "ts", "tp", "ess", "ripple_pp", "band_lo", "band_hi"]
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["metric", "value"])
            for k in keys:
                w.writerow([k, "%.8g" % m[k]])
        self.log("已导出阶跃指标 CSV：%s" % path)

    def export_step_curve(self):
        m = self.last_step_metrics
        ch_idx = self.step_wave.only_channel or 1
        if m and m.get("ok"):
            lo, hi = m["t0"] - 0.2 * max(0.01, m["t_end"] - m["t0"]), m["t_end"]
        else:
            lo, hi = self.ring.t[0], self.ring.last_time() if len(self.ring) else (0, 0)
        if not len(self.ring):
            QMessageBox.information(self, "提示", "缓存为空。")
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出阶跃曲线 CSV",
                                              time.strftime("step_wave_%Y%m%d_%H%M%S.csv"),
                                              "CSV 文件 (*.csv)")
        if not path:
            return
        i0, i1 = len(self.ring.t), 0
        from bisect import bisect_left, bisect_right
        i0 = bisect_left(self.ring.t, lo)
        i1 = bisect_right(self.ring.t, hi)
        chans = [c for c in (ch_idx, 0) if c < len(self.ring.ch)]
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["time_s"] + [self.names[c] for c in chans])
            for i in range(i0, i1):
                w.writerow(["%.6f" % self.ring.t[i]] +
                           [("%.6g" % self.ring.ch[c][i]) if i < len(self.ring.ch[c]) else "" for c in chans])
        self.log("已导出阶跃曲线 CSV：%s" % path)

    # ================================================================== Bode 扫频逻辑
    def _preset_sim_baseline(self):
        self.b_f0.setValue(50.0)
        self.b_f1.setValue(2000.0)
        self.b_n.setValue(17)
        self.b_amp.setValue(0.1)
        self.b_mcyc.setValue(10)
        self.b_settle.setValue(15.0)
        self.b_kp.setValue(1.9)
        self.b_ki.setValue(3770.0)
        self.b_r.setValue(2.0)
        self.b_l_uh.setValue(1000.0)   # 1 mH
        self.log("Bode 面板已载入 thesis 仿真基线：Kp=1.9 Ki=3770 R=2Ω L=1mH，50~2000Hz 17 点。")

    def _preset_mcu_baseline(self):
        self.b_f0.setValue(20.0)
        self.b_f1.setValue(3000.0)
        self.b_n.setValue(20)
        self.b_amp.setValue(0.2)
        self.b_mcyc.setValue(8)
        self.b_settle.setValue(20.0)
        self.b_kp.setValue(self._param_rows["Kp"].value())
        self.b_ki.setValue(self._param_rows["Ki"].value())
        self.b_r.setValue(0.30)
        self.b_l_uh.setValue(100.0)

    def _sync_bode_pi_from_step_tab(self):
        self.b_kp.setValue(self._param_rows["Kp"].value())
        self.b_ki.setValue(self._param_rows["Ki"].value())
        self.log("Bode 面板 Kp/Ki 已同步参数页当前值。")

    def _bode_model_params(self):
        return dict(kp=self.b_kp.value(), ki=self.b_ki.value(),
                    r_ohm=self.b_r.value(), l_h=self.b_l_uh.value() * 1e-6, ts_s=1e-4)

    def run_demo_sweep(self):
        if self.sweep_worker is not None and self.sweep_worker.isRunning():
            return
        mp = self._bode_model_params()
        freqs = make_log_freqs(self.b_f0.value(), self.b_f1.value(), int(self.b_n.value()))
        amp = self.b_amp.value()
        mcyc = int(self.b_mcyc.value())
        settle = self.b_settle.value() / 1000.0
        self.btn_sweep_sim.setEnabled(False)
        self.btn_sweep_cancel.setEnabled(True)
        self.b_progress.setValue(0)
        self.log("开始演示模型正弦注入 + 单点 DFT 扫频：%g~%g Hz，%d 点，A=%g A（后台线程计算）"
                 % (self.b_f0.value(), self.b_f1.value(), len(freqs), amp))
        self.sweep_worker = SweepWorker(freqs, amp, mcyc, settle,
                                        mp["kp"], mp["ki"], mp["r_ohm"], mp["l_h"], mp["ts_s"])
        self.sweep_worker.progress.connect(self._on_sweep_progress)
        self.sweep_worker.done.connect(self._on_sim_sweep_done)
        self.sweep_worker.start()

    def _on_sweep_progress(self, done_n, total, fe):
        self.b_progress.setValue(int(done_n * 100 / max(1, total)))
        self.b_progress.setFormat("%d/%d · %.1f Hz" % (done_n, total, fe))

    def cancel_demo_sweep(self):
        if self.sweep_worker is not None:
            self.sweep_worker.cancel()
            self.sweep_worker.wait(3000)
            self.sweep_worker = None
        self.btn_sweep_sim.setEnabled(True)
        self.btn_sweep_cancel.setEnabled(False)
        self.log("已取消演示扫频。")

    def _on_sim_sweep_done(self, rows):
        self.btn_sweep_sim.setEnabled(True)
        self.btn_sweep_cancel.setEnabled(False)
        self.b_progress.setValue(100)
        self.b_progress.setFormat("完成 100%")
        if rows:
            self.sweep_raw_tc = [(r[0], r[1]) for r in rows]
            self.sweep_source = "演示模型扫频"
            self._reanalyze_stored_sweep()
        self.sweep_worker = None

    def _reanalyze_stored_sweep(self):
        if not self.sweep_raw_tc:
            return
        mp = self._bode_model_params()
        derot = self.b_derot.value()
        res = analyze_frf(self.sweep_raw_tc, kp=mp["kp"], ki=mp["ki"],
                          ts_s=mp["ts_s"], derot_ts=derot)
        if not res.get("ok"):
            return
        self.sweep_analysis = res
        fs = res["freqs"]
        grid = make_log_freqs(fs[0] * 0.85, fs[-1] * 1.15, 240)
        l_db, l_ph, t_db, t_ph = [], [], [], []
        t_complex_list = []
        for f in grid:
            lc = analytic_L(f, mp["kp"], mp["ki"], mp["r_ohm"], mp["l_h"], mp["ts_s"])
            tc = analytic_T(f, mp["kp"], mp["ki"], mp["r_ohm"], mp["l_h"], mp["ts_s"])
            t_complex_list.append((f, tc))
            l_db.append(20.0 * math.log10(abs(lc)))
            t_db.append(20.0 * math.log10(abs(tc)))
            l_ph.append(math.degrees(ana.cmath.phase(lc)))
            t_ph.append(math.degrees(ana.cmath.phase(tc)))
        l_ph = ana.unwrap_deg(l_ph)
        t_ph = ana.unwrap_deg(t_ph)
        self.sweep_theory = {"freqs": grid, "l_db": l_db, "l_ph": l_ph, "t_db": t_db, "t_ph": t_ph}
        theory_res = analyze_frf(t_complex_list, kp=mp["kp"], ki=mp["ki"], ts_s=mp["ts_s"])
        self.sweep_theory_summary = theory_res.get("summary", {}) if theory_res.get("ok") else {}
        self._refresh_bode()

    def _refresh_bode(self):
        res = self.sweep_analysis
        mode = self.b_mode_combo.currentData()
        self.bode.set_data(res, mode=mode, theory=self.sweep_theory,
                           ref_curve=self.ref_curve,
                           show_theory=self.b_show_theory.isChecked())
        if not res or not res.get("ok"):
            return
        s = res["summary"]
        self.bm_cards["bw"].setText(("%.1f" % s["bw_hz"]) if math.isfinite(s["bw_hz"]) else "> fmax")
        self.bm_cards["pm"].setText(("%.2f°" % s["pm_deg"]) if math.isfinite(s["pm_deg"]) else "无交越")
        if math.isinf(s["gm_db"]):
            self.bm_cards["gm"].setText("∞ (无-180°穿越)")
        else:
            self.bm_cards["gm"].setText("%.2f dB" % s["gm_db"])
        self.bm_cards["fc"].setText(("%.1f" % s["pm_freq"]) if math.isfinite(s["pm_freq"]) else "—")
        self.bm_cards["tau"].setText(("%.2f Ts (%.0f µs)" % (s["tau_ts"], s["tau_s"] * 1e6))
                                     if math.isfinite(s["tau_ts"]) else "—")
        self.bm_cards["ms"].setText("%.2f / %.2f" % (s["ms"], s["mt"]))

        extra = []
        if self.sweep_theory_summary:
            ts_pm = self.sweep_theory_summary.get("pm_deg", float("nan"))
            if math.isfinite(ts_pm) and math.isfinite(s["pm_deg"]):
                extra.append("解析模型 PM=%.2f°，本次误差 ΔPM=%+.2f°" % (ts_pm, s["pm_deg"] - ts_pm))
        if len(s.get("cross_freqs", [])) > 1:
            extra.append("注意：检测到 %d 个 0dB 交越，PM 已取最差值" % len(s["cross_freqs"]))
        note = "公式：由 T 反推 L=T/(1−T)；S=1−T，CS=C·(1−T)，PS=T/C；多交越取最差值。"
        if extra:
            note = "  |  ".join(extra) + "\n" + note
        self.bode_note.setText(note)

    def start_board_sweep(self):
        f0, f1, amp, mc = self.b_f0.value(), self.b_f1.value(), self.b_amp.value(), int(self.b_mcyc.value())
        self.board_sweep_pts = []
        self.tabs.setCurrentIndex(2)
        self.send_command("SWEEP START %g %g %g %d" % (f0, f1, amp, mc))
        self.log("已下发板载扫频命令。若板端尚未实现 P4 扫频模块，日志区会显示 ERR 提示；也可点「演示模型 DFT 扫频」先行验证分析链路。")

    def import_frf_csv_dialog(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "导入频响 CSV（支持 simulation/results/sweep_dft.csv）", "",
            "CSV 文件 (*.csv);;所有文件 (*)")
        if not path:
            return
        try:
            rows = load_frf_csv(path)   # [(f, db, phase_unwrapped)]
            tc_list = [(f, (10.0 ** (db / 20.0)) * complex(math.cos(math.radians(ph)), math.sin(math.radians(ph))))
                       for f, db, ph in rows]
            self.sweep_raw_tc = tc_list
            self.sweep_source = "CSV: " + os.path.basename(path)
            self._reanalyze_stored_sweep()
            self.log("已导入频响 CSV（%d 个频点）：%s" % (len(rows), path))
        except Exception as e:
            QMessageBox.warning(self, "导入失败", str(e))
            self.log("频响 CSV 导入失败：%s" % e, "er")

    def import_ref_csv_dialog(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择参考频响 CSV", "", "CSV 文件 (*.csv);;所有文件 (*)")
        if not path:
            return
        try:
            rows = load_frf_csv(path)
            self.ref_curve = {
                "freqs": [r[0] for r in rows],
                "db": [r[1] for r in rows],
                "ph": [r[2] for r in rows],
                "label": "参考 " + os.path.basename(path)[:12],
            }
            self._refresh_bode()
            self.log("已叠加参考 CSV 曲线（灰色点线）：%s" % path)
        except Exception as e:
            QMessageBox.warning(self, "导入失败", str(e))

    def _clear_ref_curve(self):
        self.ref_curve = None
        self._refresh_bode()
        self.log("已清除参考 CSV 叠加曲线。")

    def export_frf_csv(self):
        if not self.sweep_raw_tc:
            QMessageBox.information(self, "提示", "当前还没有频响数据可导出。")
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出频响 CSV",
                                              time.strftime("frf_%Y%m%d_%H%M%S.csv"),
                                              "CSV 文件 (*.csv)")
        if not path:
            return
        res = self.sweep_analysis
        if res and res.get("ok"):
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow(["f_Hz", "|T|", "dB", "phase_deg", "|L|", "PM_deg_local"])
                for i, f_hz in enumerate(res["freqs"]):
                    tc = res["t_c"][i]
                    lc = res["l_c"][i]
                    # 本地相位裕度（180+相位）
                    ph_l = 180.0 + math.degrees(math.atan2(lc.imag, lc.real))
                    w.writerow(["%.4f" % f_hz, "%.6f" % abs(tc), "%.4f" % res["t_db"][i],
                                "%.4f" % res["t_ph"][i], "%.6f" % abs(lc), "%.3f" % ph_l])
        self.log("已导出频响 CSV：%s" % path)

    def _export_widget_png(self, widget, prefix):
        default = time.strftime(prefix + "_%Y%m%d_%H%M%S.png")
        path, _ = QFileDialog.getSaveFileName(self, "导出 PNG 图片", default, "PNG 图片 (*.png)")
        if not path:
            return
        try:
            pix = QPixmap(widget.size())
            widget.render(pix)
            if pix.save(path, "PNG"):
                self.log("已导出图片：%s" % path)
            else:
                QMessageBox.warning(self, "导出失败", "PNG 保存失败")
        except Exception as e:
            QMessageBox.warning(self, "导出失败", str(e))

    # ================================================================== 串口连接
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

    def toggle_connect(self):
        if self.connected:
            self.disconnect_serial()
            return
        port = self.port_combo.currentData()
        if not port:
            self.log("没有可用串口，请插入 USB-TTL 后点「刷新」；无硬件时可点「演示模式」", "er")
            return
        if self.demo:
            self.toggle_demo()
        baud = int(self.baud_combo.currentText())
        self._saved_port = str(port)
        self.worker = SerialWorker(port, baud)
        self.worker.events.connect(self._on_parser_events)
        self.worker.error.connect(self._on_serial_error)
        self.worker.start()
        self.connected = True
        self._t0 = time.perf_counter()
        self.btn_conn.setText("断开")
        self._set_status("串口已连接", "on")
        self.port_combo.setEnabled(False)
        self.baud_combo.setEnabled(False)
        self.log("串口 %s 已打开，波特率 %d，等待数据…" % (port, baud))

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

    def _on_tlm_fmt_changed(self, idx):
        val = self.tlm_fmt_combo.itemData(idx)
        if self.connected or self.demo:
            self.send_command("BIN %d" % int(val))

    def _on_tlm_rate_changed(self, idx):
        ms = int(self.tlm_rate_combo.itemData(idx))
        if ms > 0:
            self.fs_spin.setValue(max(1, int(round(1000.0 / ms))))
        if self.connected or self.demo:
            self.send_command("TLM %d" % ms)

    # ================================================================== 演示模式
    def toggle_demo(self):
        if self.demo:
            self.demo = False
            self.t_demo.stop()
            self.btn_demo.setText("演示模式")
            self.btn_demo.setObjectName("")
            self.btn_demo.style().unpolish(self.btn_demo)
            self.btn_demo.style().polish(self.btn_demo)
            self._set_status("未连接", "")
            self._set_mcu_state("—")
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
        self.visible = [self._default_vis(n) for n in self.names]
        self.names_edit.setText(",".join(self.names))
        self._rebuild_channel_list()
        self.wave.clear_cursors()
        self.demo_phase = 0
        self._demo_t = 0.0
        self._demo_acc = 0.0
        self._demo_last = time.perf_counter()
        self.demo_loop = DemoCurrentLoop(
            kp=self._param_rows["Kp"].value(), ki=self._param_rows["Ki"].value(),
            r_ohm=0.30, l_h=1e-4, ts_s=1e-4, u_max=12.0)
        self._demo_target_ref = 2.0
        self._auto_wave = self.chk_auto_wave.isChecked()
        self.demo_run_enabled = True
        self.btn_demo.setText("停止演示")
        self.btn_demo.setObjectName("demoOn")
        self.btn_demo.style().unpolish(self.btn_demo)
        self.btn_demo.style().polish(self.btn_demo)
        self._set_status("演示模式", "demo")
        self._set_mcu_state("CLOSED_LOOP")
        self.fs_spin.setValue(10000)
        self.fs = 10000.0
        self.wave.reset_view(2.0)
        self.resume_step_live()
        self.win_sec = 2.0
        self.win_combo.setCurrentIndex(self.win_combo.findData(2.0))
        self.t_demo.start(10)
        self.log("演示模式已启动：10 kHz 离散 PI+RL 电流环模型全速率 10 kHz 上报（可看清单个开关周期级上升沿与超调），支持 SET Kp/Ki、IQREF 与阶跃测试。")

    def _on_demo_tick(self):
        if not self.demo:
            return
        now = time.perf_counter()
        if self.paused:
            # 停止采集时演示信号源时间也冻结，恢复采集后波形时间无缝衔接
            self._demo_last = now
            self._demo_acc = 0.0
            return
        self._demo_acc += now - self._demo_last
        self._demo_last = now
        if self._demo_acc > 0.15:
            self._demo_acc = 0.15
        ts = self.demo_loop.ts
        k = 0
        while self._demo_acc >= ts and k < 1600:
            self._demo_acc -= ts
            t = self._demo_t
            if self._auto_wave:
                # 1 s 周期方波（高电平 0.5 s），默认 2 s 窗口正好看到两个完整周期
                phase = t % 1.0
                ref_eff = 2.0 if (0.1 <= phase < 0.6) else 0.0
                cur_ref = ref_eff
            else:
                cur_ref = self._demo_target_ref if self.demo_run_enabled else 0.0
            y = self.demo_loop.step(cur_ref, enable=self.demo_run_enabled)
            self._demo_t += ts
            # 10 kHz 全速率上报，保证数百 Hz 带宽下的 tr 与超调尖峰可分辨
            theta = 2 * math.pi * 50 * self._demo_t
            ripple = 0.02 * math.sin(2 * math.pi * 800 * t)
            idv = 0.04 * math.sin(2 * math.pi * 40 * t) + (self._rnd() - 0.5) * 0.008
            iq_disp = y + (self._rnd() - 0.5) * 0.01
            amp = iq_disp
            ia = amp * math.cos(theta) + ripple + (self._rnd() - 0.5) * 0.02
            ib = amp * math.cos(theta - 2 * math.pi / 3) + ripple + (self._rnd() - 0.5) * 0.02
            vbus = 24 + 0.15 * math.sin(2 * math.pi * 0.2 * t)
            self.push_frame([cur_ref, iq_disp, idv, ia, ib, vbus], t_override=self._demo_t)
            k += 1

    def _rnd(self):
        self.demo_phase = (self.demo_phase * 1103515245 + 12345) & 0x7FFFFFFF
        return self.demo_phase / 0x7FFFFFFF

    # ================================================================== 记录与导出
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
            self.rec_meta.setText("记录中 · %d 行" % n)
        elif n:
            self.rec_meta.setText("已停 · %d 行" % n)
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
        self.wave.set_follow_latest()
        self.resume_step_live()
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

    def export_ring_csv(self):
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

    # ================================================================== 命令与日志
    def _send_from_edit(self):
        txt = self.cmd_edit.text().strip()
        self.cmd_edit.clear()
        if txt:
            self.cmd_edit.remember(txt)
            self.send_command(txt)

    def send_command(self, text, echo_demo=True):
        text = (text or "").strip()
        if not text:
            return
        self.log("TX ▸ " + text, "tx")
        if self.connected and self.worker is not None:
            ok, err = self.worker.send(text)
            if not ok:
                self.log("发送失败：%s" % err, "er")
            return
        if self.demo and echo_demo:
            # 演示模式下模拟板端命令响应，形成完整闭环体验
            parts = text.replace(",", " ").split()
            cmd = parts[0].upper()
            if cmd == "PING":
                self.handle_event("pong", {"state": self.mcu_state, "faults": "0"})
            elif cmd == "START":
                self.demo_run_enabled = True
                self._set_mcu_state("CLOSED_LOOP")
                self.log("state=CLOSED_LOOP", "rx")
            elif cmd == "STOP":
                self.demo_run_enabled = False
                self._set_mcu_state("IDLE")
                self.log("state=IDLE", "rx")
            elif cmd in ("SET", "IQREF", "STEP"):
                if cmd == "SET" and len(parts) >= 3:
                    key, val_s = parts[1], parts[2]
                    try:
                        val = float(val_s)
                    except ValueError:
                        self.handle_event("log", "ERR bad number")
                        return
                    if key == "Kp" and val >= 0:
                        self.demo_loop.kp = val
                        self._param_rows["Kp"].set_value(val)
                        self.handle_event("param", {"Kp": val})
                    elif key == "Ki" and val >= 0:
                        self.demo_loop.ki = val
                        self._param_rows["Ki"].set_value(val)
                        self.handle_event("param", {"Ki": val})
                    elif key in ("Kpd", "Kid") and val >= 0:
                        self._param_rows[key].set_value(val)
                        self.handle_event("param", {key: val})
                    elif key == "Ilim" and 0.5 <= val <= 25.0:
                        self._param_rows["Ilim"].set_value(val)
                        self.handle_event("param", {"Ilim": val})
                    else:
                        self.handle_event("log", "ERR PARAM_RANGE")
                elif cmd in ("IQREF", "STEP") and len(parts) >= 2:
                    try:
                        v = float(parts[1])
                        self._auto_wave = False
                        self.chk_auto_wave.setChecked(False)
                        self._set_demo_ref(v)
                        self.handle_event("log", "OK iq_ref=%s" % fmt_param(v))
                    except ValueError:
                        self.handle_event("log", "ERR bad arg")
            elif cmd == "GET":
                self.handle_event("param", {k: r.value() for k, r in self._param_rows.items()})
            else:
                self.handle_event("log", "OK (demo)")
            return
        if not self.connected:
            self.log("（未连接串口，命令未发出；可在「演示模式」下体验命令闭环）", "er")

    def log(self, msg, cls=None):
        ts = time.strftime("%H:%M:%S") + ".%03d" % (int((time.time() % 1) * 1000))
        colors = {"tx": "#7dd3fc", "rx": "#86efac", "er": "#fca5a5"}
        color = colors.get(cls, "#9fb0c3")
        self.log_box.appendHtml('<span style="color:%s;">[%s] %s</span>' % (color, ts, _esc(msg)))
        sb = self.log_box.verticalScrollBar()
        sb.setValue(sb.maximum())

    # ================================================================== 波形工具栏与视图同步
    def _apply_qss(self):
        self.setStyleSheet(QSS)

    def _on_crosshair_toggled(self, checked):
        self.wave.crosshair_enabled = checked
        self.wave.update()

    def _on_cursor_mode_toggled(self, checked):
        self.wave.cursor_mode = checked
        self.wave.setCursor(Qt.CrossCursor if checked else Qt.ArrowCursor)

    def wave_clear_cursors(self):
        self.wave.clear_cursors()

    def _quick_dual_cursor(self):
        self.wave.place_both_cursors()

    def reset_wave_view(self):
        idx = self.win_combo.currentData()
        self.wave.reset_view(float(idx) if idx else 5.0)
        self.win_sec = self.wave.view_span
        self._sync_timeline_from_wave()

    def resume_live(self):
        self.wave.set_follow_latest()   # 内部发出 viewChanged，由 _sync_timeline_from_wave 统一恢复采集
        self._sync_timeline_from_wave()

    def _on_wave_hover(self, s):
        self.readout.setText(s if s else WaveformWidget.HINT_TEXT)

    def _on_wave_measure(self, s):
        self.measure_label.setText(s if s else "游标：点「双游标」或开「点选」")

    def _sync_timeline_from_wave(self):
        w = self.wave
        span = w.view_span
        self.win_sec = span
        tv = w._time_view()
        if tv is not None:
            t_start, t_end = tv
            z0 = w._zero_time()
            if span < 0.5:
                self.tl_label.setText("t = %.4f ~ %.4f s" % (t_start - z0, t_end - z0))
            elif span < 5:
                self.tl_label.setText("t = %.3f ~ %.3f s" % (t_start - z0, t_end - z0))
            else:
                self.tl_label.setText("t = %.2f ~ %.2f s" % (t_start - z0, t_end - z0))
        lo, hi = w.visible_span_limits()
        cur_end = w.current_view_end()
        frac = 1.0 if hi <= lo else max(0.0, min(1.0, (cur_end - lo) / (hi - lo)))
        self._syncing_scroll = True
        self.timeline.setValue(int(round(frac * 10000)))
        self._syncing_scroll = False

        # 暂停/回看状态同步：w.paused 为 True 即示波器 STOP（停止采集）
        was_paused = self.paused
        self.paused = bool(w.paused)
        if self.paused and not was_paused:
            self._pause_wall_t = time.perf_counter()
            self.fps = 0.0
            self.stat_fps.setText("0 Hz")
        elif was_paused and not self.paused:
            # 墙钟时基补偿暂停期间流逝的时间，恢复后时间戳紧接上一帧不跳变
            self._t0 += time.perf_counter() - self._pause_wall_t
        self.btn_pause.setText("继续" if self.paused else "暂停")
        self.btn_pause.setToolTip(
            "恢复采集 (RUN)：重新接收并记录新数据，回到实时波形（暂停期间的数据未采集）"
            if self.paused else
            "停止采集 (STOP)：像示波器一样停止接收新数据并冻结波形（串口日志与命令回执仍正常接收）")
        show_pill = w.paused or not w.follow_live
        self.pill_paused.setText("STOP · 已停止采集" if w.paused else "回看历史（仍在采集）")
        self.pill_paused.setVisible(show_pill)

    def _on_timeline_scroll(self, val):
        """拖动底部时间轴只移动视图位置，绝不改变采集开关（paused / STOP）。"""
        if self._syncing_scroll:
            return
        w = self.wave
        lo, _ = w.visible_span_limits()
        t_last = w.state.ring.last_time() if len(w.state.ring) else lo
        hi = max(lo, t_last)
        t_new_end = lo + (min(max(val, 0), 10000) / 10000.0) * (hi - lo)
        if w.paused:
            # STOP 态：只平移冻结视窗；拉到最右也只是对齐最新已采数据，仍保持停止采集，须显式点「继续」恢复
            w.paused = True
            w.follow_live = False
            w.view_end_fixed = hi if val >= 9995 else min(t_new_end, hi)
            w.view_end_offset = 0.0
            if w.zero_t is None:
                w.zero_t = hi
        elif val >= 9995:
            # 运行态拉到最右：恢复实时跟随视图（采集本来就在继续，不涉及解除暂停）
            w.follow_live = True
            w.view_end_fixed = hi
            w.view_end_offset = 0.0
        else:
            # 运行态拉到历史段：仅进入“回看历史（仍在采集）”，新数据继续写入缓存
            w.follow_live = False
            w.view_end_fixed = min(t_new_end, hi)
            w.view_end_offset = 0.0
            w.zero_t = hi
        w.viewChanged.emit()
        w.update()

    def _on_win_changed(self, idx):
        val = self.win_combo.itemData(idx)
        if val is None:
            return
        self.win_sec = float(val)
        self.wave.default_span = self.win_sec
        self.wave.view_span = self.win_sec
        self.wave.reset_scale()
        self.wave.viewChanged.emit()
        self.wave.update()

    def _on_tb_changed(self, idx):
        self.time_base = self.tb_combo.itemData(idx)
        if self.time_base == "wall":
            self._t0 = time.perf_counter()

    def _on_fs_changed(self, val):
        self.fs = float(val)

    def toggle_pause(self):
        # set_paused 会同步冻结/释放视窗并发出 viewChanged，统一刷新采集开关与界面状态
        self.wave.set_paused(not self.paused)
        self.wave.update()

    # ================================================================== 定时刷新与设置
    def _on_repaint(self):
        # 暂停时波形显示冻结，但十字线/游标交互在 mouseMove 中已直接触发 update
        cur_tab = self.tabs.currentIndex() if hasattr(self, "tabs") else 0
        if cur_tab == 0:
            if self.dirty and not self.wave.paused:
                self.wave.update()
            if not self.wave.paused:
                # 运行态（实时跟随或回看历史）同步底部滚动条位置与 t_end 标签（不触发 setValue 回调）
                self._sync_timeline_from_wave()
        elif cur_tab == 1:
            # 参数与阶跃页：无论实时跟随还是定格分析阶跃，都定时重绘，保证十字线/拖动即时响应
            self.step_wave.update()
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
            s.setValue("win_sec", self.wave.view_span)
            s.setValue("time_base", self.time_base)
            s.setValue("fs", int(self.fs))
            s.setValue("baud", self.baud_combo.currentText())
            port = self.port_combo.currentData() or self._saved_port
            if port:
                s.setValue("port", str(port))
            s.sync()
        except Exception:
            pass

    def closeEvent(self, ev):
        self._save_settings()
        for t in self._step_timers:
            t.stop()
        self.t_demo.stop()
        if self.sweep_worker is not None and self.sweep_worker.isRunning():
            self.sweep_worker.cancel()
            self.sweep_worker.wait(1500)
        if self.worker:
            self.worker.stop()
        ev.accept()


def main():
    app = QApplication(sys.argv)
    app.setApplicationName(APP_TITLE)
    win = MainWindow(auto_demo=("--demo" in sys.argv))
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

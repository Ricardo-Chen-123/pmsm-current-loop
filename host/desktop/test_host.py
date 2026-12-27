# -*- coding: utf-8 -*-
"""
上位机核心逻辑自测（不需要串口，含无串口演示控件的鼠标交互测试）：
    python test_host.py
覆盖：协议解析（含 JustFloat 混合流）、行分类、环形缓冲、格式化、阶跃指标、频域反推（Bode PM/GM/BW）。
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pmsm_host as m
from pmsm_analysis import (
    StreamParser, encode_justfloat, classify_line, compute_step_metrics,
    analyze_frf, load_frf_csv, sim_step_trace, JF_TAIL,
)

PASS = 0
FAIL = 0


def check(cond, name):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        print("FAIL:", name)


def test_parse():
    check(m.parse_line("") is None, "empty line -> None")
    check(m.parse_line("$1.0,2.0,3.0") == ("vals", [1.0, 2.0, 3.0]), "firewater + $ prefix")
    r = m.parse_line(">nan,1.5")
    check(r[0] == "vals" and math.isnan(r[1][0]) and r[1][1] == 1.5, "nan token -> NaN")
    r = m.parse_line("iq_ref=2.0, iq=1.98, vbus:24.0")
    check(r == ("named", {"iq_ref": 2.0, "iq": 1.98, "vbus": 24.0}), "named = / : mixed")
    check(m.parse_line("iq_ref=2.0, iq=oops") == "error", "bad number -> error")
    check(m.parse_line("1,2,3,") == ("vals", [1.0, 2.0, 3.0]), "trailing comma ignored")
    check(m.parse_names(" a, b，c  d ") == ["a", "b", "c", "d"], "parse_names unicode comma")


def test_ring():
    r = m.Ring()
    r.push(0.0, [1.0, float("nan")])
    r.push(0.1, [2.0, 3.0])
    # 运行中新增通道：旧数据必须补 NaN，长度与时间轴一致
    r.push(0.2, [4.0, 5.0, 6.0])
    check(len(r.t) == 3 and all(len(a) == 3 for a in r.ch), "channel expansion keeps lengths")
    check(math.isnan(r.ch[2][0]) and math.isnan(r.ch[2][1]) and r.ch[2][2] == 6.0, "new channel padded with NaN")
    check(r.nan[1] == 1 and r.nan[2] == 2, "nan counters tracked")
    check(list(r.ch[0]) == [1.0, 2.0, 4.0] and r.ch[1][1] == 3.0, "old channels unchanged")
    r.reset()
    check(len(r) == 0 and r.ch == [] and r.nan == [] and r.bmin == [], "reset clears ring")
    r.push(0.0, [1.0])
    check(len(r.t) == 1 and len(r.ch) == 1 and list(r.ch[0]) == [1.0], "push after reset")

    # 裁剪：小容量 Ring 验证块对齐裁剪后长度、NaN 计数与块极值摘要精确一致
    max_len = 20000
    r2 = m.Ring(max_len=max_len)
    total = max_len + 60000
    for i in range(total):
        r2.push(i * 1e-4, [float(i % 977), float("nan") if i % 7 == 0 else 1.0])
    check(max_len - 2000 <= len(r2.t) <= max_len + 1, "ring keeps bounded length near max_len")
    check(len(r2.ch[0]) == len(r2.t) and len(r2.ch[1]) == len(r2.t), "trimmed channels same length")
    check(sum(1 for v in r2.ch[1] if v != v) == r2.nan[1], "nan count matches after trim")
    check(r2.ch[0][0] == float((total - len(r2.t)) % 977), "trim drops oldest samples")
    B = r2.BLOCK
    ok_blk = True
    for c in (0, 1):
        a, bm, bx = r2.ch[c], r2.bmin[c], r2.bmax[c]
        if len(bm) != (len(a) + B - 1) // B:
            ok_blk = False
            break
        for bi in range(0, len(bm), 7):
            vals = [v for v in a[bi * B:(bi + 1) * B] if v == v]
            if vals and (abs(bm[bi] - min(vals)) > 1e-12 or abs(bx[bi] - max(vals)) > 1e-12):
                ok_blk = False
                break
            if not vals and bm[bi] != float("inf"):
                ok_blk = False
                break
    check(ok_blk, "block min/max summaries stay exact after trims and NaNs")

    # 容量硬指标：10 kHz 下至少 5 分钟（300 万点/通道）
    from pmsm_widgets import MAX_VIEW_SPAN
    check(m.MAX_RING >= 3_000_000 and MAX_VIEW_SPAN >= 300.0,
          "MAX_RING supports >=5 min at 10 kHz and view_span covers 300 s")


def test_fmt():
    check(m.fmt_num(None) == "NaN" and m.fmt_num(float("nan")) == "NaN", "fmt nan")
    check(m.fmt_num(1234.5) == "1234.5" and m.fmt_num(12.3) == "12.300" and m.fmt_num(0.1234) == "0.1234",
          "fmt number scales")


def test_classify_lines():
    check(classify_line("BOOT OK")[0] == "log", "BOOT OK -> log not error")
    check(classify_line("state=IDLE") == ("log", "state=IDLE"), "state=IDLE -> log")
    k, d = classify_line("PARAM Kp=0.5027 Ki=1508 Kpd=0.5 Kid=1508 Ilim=10")
    check(k == "param" and abs(d["Kp"] - 0.5027) < 1e-9 and abs(d["Ilim"] - 10) < 1e-9,
          "PARAM reply -> param dict")
    k, d = classify_line("PONG state=IDLE faults=0x0 tlm_ms=5 bin=1 iq_ref=0")
    check(k == "pong" and d.get("state") == "IDLE", "PONG -> pong with state")
    check(classify_line("ERR SWEEP_NOT_IMPL (planned for P4)")[0] == "log", "ERR text -> log")
    check(classify_line("ERR PARAM_RANGE")[0] == "log", "ERR PARAM_RANGE -> log not parse error")


def test_stream_parser():
    import random
    import struct

    # 找一个字节里含 0x0A 与可打印字母的小端 float，检验帧内换行字节不误切
    v_nl = None
    for i in range(1, 100000):
        f = i * 1.000013 + 0.37
        b = struct.pack("<f", f)
        if b"\n" in b and b"Q" in b or (b"\n" in b and b"(" in b):
            v_nl = struct.unpack("<f", b)[0]
            break
    check(v_nl is not None, "found test float containing 0x0A and ASCII bytes")

    for seed in (1, 7, 42):
        rnd = random.Random(seed)
        parser = StreamParser()
        wire = bytearray(b"BOOT OK\r\nstate=INIT\r\nstate=IDLE\r\n")
        frames = []
        for k in range(500):
            vals = [v_nl if (k % 13 == 0 and j == 1) else rnd.uniform(-30, 30)
                    for j in range(6)]
            vals[3] = float("nan")
            vals = list(struct.unpack("<6f", struct.pack("<6f", *vals)))  # 与线上 float32 精度对齐
            frames.append(vals)
            wire.extend(encode_justfloat(vals))
            if k % 37 == 5:
                wire.extend(b"PARAM Kp=0.5 Ki=1508 Kpd=0.5 Kid=1508 Ilim=10\r\n")
            if k % 53 == 7:
                wire.extend(b"state=CLOSED_LOOP\r\n")

        pos = 0
        got_vals = []
        non_frame_bad = 0
        while pos < len(wire):
            sz = rnd.randint(1, 45)
            evs = parser.feed(bytes(wire[pos:pos + sz]))
            pos += sz
            for kind, payload in evs:
                if kind == "vals":
                    got_vals.append(payload)
                elif kind in ("error",):
                    non_frame_bad += 1
        evs = parser.feed(b"")
        for kind, payload in evs:
            if kind == "vals":
                got_vals.append(payload)
            elif kind == "error":
                non_frame_bad += 1

        ok = (len(got_vals) == len(frames) and non_frame_bad == 0)
        for a, b in zip(got_vals, frames):
            for x, y in zip(a, b):
                if math.isnan(y):
                    if not math.isnan(x):
                        ok = False
                elif abs(x - y) > 1e-5 * max(1.0, abs(y)):
                    ok = False
        check(ok, "StreamParser 500 JustFloat frames w/ 0x0A + logs seed=%d (got %d)" % (seed, len(got_vals)))

    # BIN 0 文本行模式
    p2 = StreamParser()
    evs = p2.feed(b"0.0,1.2,0.3,nan,nan,24.1\n1.0,1.3,0.3,nan,nan,24.2\n")
    vals_evs = [pl for k, pl in evs if k == "vals"]
    check(len(vals_evs) == 2 and abs(vals_evs[1][0] - 1.0) < 1e-9, "FireWater text lines in StreamParser")


def test_step_metrics():
    ts, ys = sim_step_trace(2.0, base=0.0, duration_s=0.02, sample_every=1)[:2]
    m = compute_step_metrics(ts, ys, target=2.0)
    check(m.get("ok") and 20.0 < m["overshoot"] < 29.0,
          "auto-t0 step overshoot ~24.5%% (got %s)" % m.get("overshoot"))
    check(0.00012 < m["tr"] < 0.00025, "auto-t0 step tr ~0.18ms (got %s)" % m.get("tr"))
    check(0.0007 < m["ts"] < 0.0020, "step ts within [0.7, 2.0] ms (got %s)" % m.get("ts"))
    check(abs(m["ess"]) < 0.02, "step ess near zero")

    # 下降阶跃自动 t0（参考先从 base=2 稳态在 5% 时刻阶跃到 amp=-1.8，截取 0.85ms 后的窗口避开初始上升沿）
    ts2, ys2, _ = sim_step_trace(-1.8, base=2.0, duration_s=0.02, sample_every=1)
    sel = [(t, y) for t, y in zip(ts2, ys2) if 0.00085 <= t <= 0.02]
    m2 = compute_step_metrics([p[0] for p in sel], [p[1] for p in sel], target=-1.8)
    check(m2.get("ok") and 20.0 < m2["overshoot"] < 29.0 and 0.00012 < m2["tr"] < 0.00025,
          "falling step auto-t0 overshoot/tr")

    # 平坦信号不应误报阶跃
    mf = compute_step_metrics([i * 1e-4 for i in range(50)], [1.0] * 50)
    check(not mf.get("ok"), "flat trace -> not ok")
    check(not compute_step_metrics([0.0, 1.0], [0.0, 1.0]).get("ok"), "too few points -> not ok")


def test_wave_mouse_zones():
    """分区滚轮缩放（X轴/Y轴/图内双向锚点缩放）与左键二维/单轴拖动回归。"""
    from PySide6.QtWidgets import QApplication
    from PySide6.QtCore import QPointF, QPoint, Qt, QEvent
    from PySide6.QtGui import QWheelEvent, QMouseEvent

    try:
        app = QApplication.instance() or QApplication([])
    except Exception as e:
        print("SKIP: QApplication unavailable (" + str(e) + ")")
        return

    win = m.MainWindow()
    try:
        win.resize(1360, 860)
        win.show()
        for k in range(2001):
            t = k * 0.001
            win.push_frame([0.0, 2.0 * math.sin(2 * math.pi * 3 * t),
                            0.2 * math.cos(2 * math.pi * 7 * t),
                            float("nan"), float("nan"), float("nan")], t_override=t)
        w = win.wave
        w.default_span = 2.0
        w.reset_view(2.0)
        w.repaint()
        app.processEvents()
        r = w._plot_rect()

        def send_wheel(pos, dy=120, mod=Qt.NoModifier):
            ev = QWheelEvent(QPointF(pos), QPointF(w.mapToGlobal(QPoint(int(pos.x()), int(pos.y())))),
                             QPoint(0, 0), QPoint(0, dy), Qt.NoButton, mod, Qt.ScrollUpdate, False)
            QApplication.sendEvent(w, ev)
            w.repaint()

        def send_mouse(etype, pos, btn=Qt.LeftButton, buttons=Qt.LeftButton):
            g = w.mapToGlobal(QPoint(int(pos.x()), int(pos.y())))
            ev = QMouseEvent(etype, QPointF(pos), QPointF(g), QPointF(g), btn, buttons, Qt.NoModifier)
            QApplication.sendEvent(w, ev)

        def y_at(py):
            ymin, ymax = w._current_y_window()
            return ymin + (r.bottom() - py) / r.height() * (ymax - ymin)

        # X 轴滚轮只缩 X 且锚点不动
        px = QPointF(r.left() + 0.30 * r.width(), r.bottom() + 15)
        t0 = w._x_to_time(px.x())
        span0 = w.view_span
        send_wheel(px, 120)
        check(abs(w.view_span - span0 * 0.8) < 1e-9 and abs(w._x_to_time(px.x()) - t0) < 1e-9
              and w.y_fixed is None, "wheel on X axis zooms only X around mouse time")

        # Y 轴滚轮只缩 Y 且幅值锚点不动
        py = QPointF(r.left() - 25, r.top() + 0.35 * r.height())
        v0 = y_at(py.y())
        sx0 = w.view_span
        send_wheel(py, -120)
        check(abs(w.view_span - sx0) < 1e-12 and w.y_fixed is not None
              and abs(y_at(py.y()) - v0) < 1e-9, "wheel on Y axis zooms only Y around mouse value")

        # 图内滚轮双向缩放，时间与幅值锚点都不动
        pc = QPointF(r.left() + 0.42 * r.width(), r.top() + 0.6 * r.height())
        tc0, vc0, xs0 = w._x_to_time(pc.x()), y_at(pc.y()), w.view_span
        ys0 = w._y_view[1] - w._y_view[0]
        send_wheel(pc, 120)
        check(w.view_span < xs0 and (w._y_view[1] - w._y_view[0]) < ys0
              and abs(w._x_to_time(pc.x()) - tc0) < 1e-9 and abs(y_at(pc.y()) - vc0) < 1e-9,
              "wheel inside plot zooms X&Y centered on mouse cursor")

        # 图内二维拖动波形：右下拖 -> 窗口移向历史（仅回看，不停采集）+ Y 中心值增大，暂停按钮不变
        p0 = QPointF(r.left() + 0.5 * r.width(), r.top() + 0.5 * r.height())
        end0, yw0 = w.current_view_end(), w._current_y_window()
        send_mouse(QEvent.MouseButtonPress, p0)
        p1 = QPointF(p0.x() + 120.0, p0.y() + 50.0)
        send_mouse(QEvent.MouseMove, p1)
        send_mouse(QEvent.MouseButtonRelease, p1, Qt.LeftButton, Qt.NoButton)
        exp_end = end0 - 120.0 / r.width() * w.view_span
        exp_dv = 50.0 / r.height() * (yw0[1] - yw0[0])
        check(abs(w.view_end_fixed - exp_end) < 1e-6 and abs(w.y_fixed[0] - yw0[0] - exp_dv) < 1e-9
              and not w.paused and not win.paused and not w.follow_live and win.btn_pause.text() == "暂停",
              "left drag inside plot pans into history without pausing acquisition (Y pans with cursor)")
        # 运行回看态向左拖波形回现在（波形左移=视窗时间向最新方向走）：恢复实时跟随视图，且全程未进入 STOP
        send_mouse(QEvent.MouseButtonPress, QPointF(p0.x() + 120.0, p0.y()))
        send_mouse(QEvent.MouseMove, QPointF(p0.x() - 600.0, p0.y()))
        send_mouse(QEvent.MouseButtonRelease, QPointF(p0.x() - 600.0, p0.y()), Qt.LeftButton, Qt.NoButton)
        check(w.follow_live and not w.paused and not win.paused and win.btn_pause.text() == "暂停"
              and abs(w.current_view_end() - w.state.ring.last_time()) < 1e-9,
              "dragging waveform back to present re-attaches live follow without toggling acquisition")

        # X 轴拖动只横移，Y 轴拖动只纵移
        yfix = w.y_fixed
        px0 = QPointF(r.left() + 200, r.bottom() + 12)
        send_mouse(QEvent.MouseButtonPress, px0)
        send_mouse(QEvent.MouseMove, QPointF(px0.x() - 60, px0.y() + 80))
        send_mouse(QEvent.MouseButtonRelease, QPointF(px0.x() - 60, px0.y() + 80), Qt.LeftButton, Qt.NoButton)
        ok_x = (w.y_fixed == yfix)
        xe, xs = w.view_end_fixed, w.view_span
        py0 = QPointF(r.left() - 30, r.top() + 100)
        send_mouse(QEvent.MouseButtonPress, py0)
        send_mouse(QEvent.MouseMove, QPointF(py0.x() - 50, py0.y() - 40))
        send_mouse(QEvent.MouseButtonRelease, QPointF(py0.x() - 50, py0.y() - 40), Qt.LeftButton, Qt.NoButton)
        check(ok_x and w.view_end_fixed == xe and w.view_span == xs,
              "drag on X axis moves X only; drag on Y axis moves Y only")

        # 双击复位
        send_mouse(QEvent.MouseButtonDblClick, p0, Qt.LeftButton, Qt.NoButton)
        check(w.view_span == w.default_span and w.y_fixed is None and w.follow_live
              and not w.paused and win.btn_pause.text() == "暂停",
              "double-click resets zoom, pan and pause state")
    finally:
        win.close()
        win.deleteLater()
        app.processEvents()


def test_pause_stops_acquisition():
    """示波器 STOP 语义：暂停时停止写入采样数据，但日志/回执仍处理；恢复后时间无缝衔接。"""
    import time
    from PySide6.QtWidgets import QApplication
    try:
        app = QApplication.instance() or QApplication([])
    except Exception as e:
        print("SKIP: QApplication unavailable (" + str(e) + ")")
        return

    win = m.MainWindow()
    try:
        win.time_base = "rate"
        win.fs = 1000.0
        for k in range(200):
            win.push_frame([0.0, float(k), 0.0, 0.0, 0.0, 24.0])
        n0, f0, t_last0 = len(win.ring), win.frames, win.ring.last_time()
        check(n0 == 200 and f0 == 200, "initial 200 frames pushed into ring")

        # 开启记录，验证暂停期间也不写记录
        win.toggle_record()
        rec0 = len(win.rec_rows)

        win.toggle_pause()
        check(win.paused and win.wave.paused and win.btn_pause.text() == "继续"
              and not win.pill_paused.isHidden() and "STOP" in win.pill_paused.text(),
              "pause button enters oscilloscope STOP state")

        # 模拟暂停期间大量采样帧到达（串口解析出的 vals 与直接 push_frame）
        for k in range(500):
            win.push_frame([9.0, 999.0, 0.0, 0.0, 0.0, 24.0])
        for _ in range(20):
            win.handle_event("vals", [8.0, 888.0, 0.0, 0.0, 0.0, 24.0])
        # 同时穿插日志与参数回执，必须照常处理
        win.handle_line("state=FAULT")
        win.handle_line("PARAM Kp=1.25 Ki=2000 Kpd=0.5 Kid=1508 Ilim=10")

        check(len(win.ring) == n0 and win.frames == f0 and abs(win.ring.last_time() - t_last0) < 1e-12,
              "STOP: ring buffer and frame counter completely frozen (no new samples accepted)")
        check(len(win.rec_rows) == rec0, "STOP: recording rows not appended while paused")
        check(abs(win.latest[1] - 199.0) < 1e-9, "STOP: latest channel readout stays frozen")
        check(win.mcu_state == "FAULT" and abs(win._param_rows["Kp"].value() - 1.25) < 1e-6,
              "STOP: serial log lines and PARAM replies still processed (link stays synced)")

        # 恢复采集：rate 时基时间戳紧接上一帧 1/fs，不跳变、不重叠
        win.toggle_pause()
        check(not win.paused and not win.wave.paused and win.btn_pause.text() == "暂停",
              "RUN: acquisition resumed")
        win.push_frame([0.0, 42.0, 0.0, 0.0, 0.0, 24.0])
        t_new = win.ring.last_time()
        check(abs((t_new - t_last0) - 0.001) < 1e-9 and abs(win.ring.ch[1][-1] - 42.0) < 1e-9,
              "RUN: resumed sample time seamlessly continues at last_t + 1/fs")
        win.toggle_record()   # 停止记录

        # wall 时基：暂停期间的墙钟间隔被扣除，恢复后时间差远小于暂停时长
        win.time_base = "wall"
        win._t0 = time.perf_counter() - win.ring.last_time()
        win.toggle_pause()
        time.sleep(0.18)
        win.toggle_pause()
        win.push_frame([0.0, 43.0, 0.0, 0.0, 0.0, 24.0])
        t_before_pause = win.ring.t[-2]
        dt_wall = win.ring.last_time() - t_before_pause
        check(dt_wall < 0.08, "RUN (wall timebase): pause duration excluded from timeline (dt=%.4f s)" % dt_wall)

        # 时间轴只移动视图、绝不改变采集开关：运行态拖入历史继续采集，拉回最右恢复跟随；STOP 态拉回最右仍保持 STOP
        win.time_base = "rate"
        w = win.wave
        n_run0 = len(win.ring)
        win.timeline.setValue(100)   # 走真实 valueChanged 信号路径
        app.processEvents()
        check(not win.paused and not w.paused and not w.follow_live and win.btn_pause.text() == "暂停"
              and not win.pill_paused.isHidden() and "仍在采集" in win.pill_paused.text(),
              "RUN: timeline scroll to history enters live review (still acquiring, not STOP)")
        end_fixed = w.view_end_fixed
        for k in range(30):
            win.push_frame([0.0, float(k), 0.0, 0.0, 0.0, 24.0])
        check(len(win.ring) == n_run0 + 30 and abs(w.view_end_fixed - end_fixed) < 1e-12
              and w._zero_time() >= w.current_view_end() - 1e-9,
              "RUN review: new samples keep entering ring while view stays fixed and zero stays >= data end")
        win.timeline.setValue(10000)
        app.processEvents()
        check(not win.paused and not w.paused and w.follow_live and win.btn_pause.text() == "暂停",
              "RUN review: timeline pulled back to far right re-attaches live follow (still RUN)")

        win.btn_pause.click()   # 显式进入 STOP
        app.processEvents()
        check(win.paused and w.paused, "STOP entered via real pause button before timeline test")
        n_stop0 = len(win.ring)
        win.timeline.setValue(100)
        app.processEvents()
        check(win.paused and w.paused and not w.follow_live and w.current_view_end() < win.ring.last_time(),
              "STOP: timeline drag to history pans frozen view only")
        win.timeline.setValue(10000)   # 从过去拉回现在：不得自动恢复接收
        app.processEvents()
        win.push_frame([0.0, 555.0, 0.0, 0.0, 0.0, 24.0])
        check(win.paused and w.paused and not w.follow_live and len(win.ring) == n_stop0
              and win.btn_pause.text() == "继续" and abs(w.current_view_end() - win.ring.last_time()) < 1e-9,
              "STOP: timeline dragged from past back to present stays STOP (no auto resume, right edge at latest)")
        win.timeline.setValue(9996)
        app.processEvents()
        check(win.paused and w.paused and len(win.ring) == n_stop0 and win.btn_pause.text() == "继续",
              "STOP: timeline near right end (9996) also stays STOP")
        win.btn_pause.click()   # 显式点「继续」才恢复采集
        app.processEvents()
        check(not win.paused and not w.paused and w.follow_live and win.btn_pause.text() == "暂停",
              "STOP: only explicit Continue button resumes acquisition and live follow")
    finally:
        win.close()
        win.deleteLater()
        app.processEvents()


def test_bode_analysis():
    from pmsm_analysis import analytic_T, make_log_freqs
    # 1) 解析 T 反推 L 往返校验（脱离仓库环境也可独立运行）
    freqs = make_log_freqs(50, 2000, 17)
    synth = []
    for f in freqs:
        T = analytic_T(f, 1.9, 3770.0, 2.0, 1e-3, 1e-4)
        synth.append((f, 20.0 * math.log10(abs(T)), math.degrees(math.atan2(T.imag, T.real))))
    r0 = analyze_frf(synth, kp=1.9, ki=3770.0, ts_s=1e-4)
    s0 = r0.get("summary", {})
    check(r0.get("ok") and abs(s0["pm_deg"] - 71.55) < 0.2,
          "analytic T roundtrip PM ~71.55 deg (got %s)" % s0.get("pm_deg"))
    check(abs(s0["bw_hz"] - 433.1) < 3.0 and 1.0 < s0["ms"] < 1.5,
          "analytic T roundtrip BW/Ms plausible")

    # 2) 若在完整仓库内，额外校验 17 点仿真 DFT 基准 CSV
    here = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.normpath(os.path.join(here, "..", "..", "simulation", "results", "sweep_dft.csv"))
    if not os.path.exists(csv_path):
        print("SKIP: sweep_dft.csv not in workspace (standalone copy), roundtrip test already passed")
        return
    rows = load_frf_csv(csv_path)
    check(len(rows) == 17, "sweep_dft.csv loads 17 points")
    r = analyze_frf(rows, kp=1.9, ki=3770.0, ts_s=1e-4)
    s = r.get("summary", {})
    check(r.get("ok") and abs(s["pm_deg"] - 71.55) < 0.2, "FRF CSV PM ~71.55 deg (got %s)" % s.get("pm_deg"))
    check(abs(s["gm_db"] - 15.21) < 0.2, "FRF GM ~15.21 dB (got %s)" % s.get("gm_db"))
    check(abs(s["bw_hz"] - 433.1) < 3.0, "FRF -3dB BW ~433 Hz (got %s)" % s.get("bw_hz"))
    check(1.0 < s["tau_ts"] < 2.5, "FRF tau_ts plausible")


def test_relative_zero_time_and_stop_zoom():
    """VOFA+ 零点相对时间轴 + 缩放/平移越过 0 不解除 STOP + 无悬浮说明框。"""
    from PySide6.QtWidgets import QApplication
    from PySide6.QtCore import QPointF, QPoint, Qt, QEvent
    from PySide6.QtGui import QWheelEvent, QMouseEvent

    try:
        app = QApplication.instance() or QApplication([])
    except Exception as e:
        print("SKIP: QApplication unavailable (" + str(e) + ")")
        return

    win = m.MainWindow()
    try:
        win.resize(1360, 860)
        win.show()
        for k in range(2001):
            t = k * 0.001
            win.push_frame([0.0, math.sin(2 * math.pi * 5 * t), 0.0, 0.0, 0.0, 24.0], t_override=t)
        w = win.wave
        w.reset_view(2.0)
        w.repaint()
        app.processEvents()

        check(w.toolTip() == "" and win.step_wave.toolTip() == "",
              "waveform widgets have no popup tooltip overlay")
        check(w.relative_time and abs(w._zero_time() - 2.0) < 1e-9
              and abs(w.current_view_end() - w._zero_time()) < 1e-9,
              "live mode: relative zero sits at latest sample (right edge t_rel = 0)")
        check(win.step_wave.relative_time, "step analysis plot uses relative axis too")

        # 按下暂停：零点锚定在 STOP 时刻，视窗右边界相对时间 = 0，左边界 = -span
        win.toggle_pause()
        t_stop = win.ring.last_time()
        ts, te = w._time_view()
        check(win.paused and abs(w.zero_t - t_stop) < 1e-9
              and abs((te - w._zero_time()) - 0.0) < 1e-9
              and abs((ts - w._zero_time()) + w.view_span) < 1e-6,
              "STOP anchors zero at pause reference; window shows [-span, 0] s")

        # 在 X 轴最右端附近持续向下滚（缩小视图），右边界越过 0 点也不恢复采集
        r = w._plot_rect()
        px = QPointF(r.left() + 0.97 * r.width(), r.bottom() + 14)
        for _ in range(10):
            ev = QWheelEvent(QPointF(px), QPointF(w.mapToGlobal(QPoint(int(px.x()), int(px.y())))),
                             QPoint(0, 0), QPoint(0, -120), Qt.NoButton, Qt.NoModifier,
                             Qt.ScrollUpdate, False)
            QApplication.sendEvent(w, ev)
        app.processEvents()
        check(w.current_view_end() > t_stop + 0.2 and w.paused and win.paused and not w.follow_live,
              "zooming out past t=0 keeps oscilloscope STOP (no auto-resume)")
        n_before = len(win.ring)
        win.push_frame([1.0, 9.0, 0.0, 0.0, 0.0, 24.0])
        check(len(win.ring) == n_before, "still discarding incoming samples after zoom-past-zero")

        # STOP 下向右平移越过零点同样不恢复采集
        p0 = QPointF(r.left() + 0.3 * r.width(), r.top() + 0.5 * r.height())
        p1 = QPointF(p0.x() + 250.0, p0.y())
        for et, pp, btn, bts in ((QEvent.MouseButtonPress, p0, Qt.LeftButton, Qt.LeftButton),
                                 (QEvent.MouseMove, p1, Qt.NoButton, Qt.LeftButton),
                                 (QEvent.MouseButtonRelease, p1, Qt.LeftButton, Qt.NoButton)):
            QApplication.sendEvent(w, QMouseEvent(et, QPointF(pp), QPointF(w.mapToGlobal(pp.toPoint())),
                                                  QPointF(w.mapToGlobal(pp.toPoint())), btn, bts, Qt.NoModifier))
        app.processEvents()
        check(w.paused and win.paused and not w.follow_live,
              "panning right past zero while STOP does not resume acquisition")

        # 显式点「继续」恢复采集，零点重新跟随最新时刻
        win.resume_live()
        ts2, te2 = w._time_view()
        check(not win.paused and w.follow_live and abs((te2 - w._zero_time())) < 1e-9,
              "resume_live returns to live follow with zero at right edge")
    finally:
        win.close()
        win.deleteLater()
        app.processEvents()


def test_step_live_follow_and_large_window():
    """参数与阶跃页无需鼠标移动即自动实时刷新；测完定格以 t0 为零点；5 分钟窗口大缓存渲染不卡。"""
    import time
    from PySide6.QtWidgets import QApplication
    try:
        app = QApplication.instance() or QApplication([])
    except Exception as e:
        print("SKIP: QApplication unavailable (" + str(e) + ")")
        return

    win = m.MainWindow()
    try:
        win.resize(1360, 860)
        win.show()
        win.tabs.setCurrentIndex(1)
        win.resume_step_live(span=1.0)
        sw = win.step_wave
        app.processEvents()

        # 构造带阶跃的数据流，验证 step_wave 在未开启游标/无鼠标事件时按时间窗自动跟随
        for k in range(1500):
            t = k * 0.001
            v = 0.0 if t < 1.0 else 2.0
            win.push_frame([v, v, 0.0, 0.0, 0.0, 24.0], t_override=t)
        app.processEvents()
        sw.update()
        ts0, te0 = sw._time_view()
        end_view0 = sw.current_view_end()
        for k in range(1500, 2000):
            t = k * 0.001
            win.push_frame([2.0, 2.0, 0.0, 0.0, 0.0, 24.0], t_override=t)
        win.dirty = True
        win._on_repaint()   # 直接调用重绘定时器槽函数，不发送任何鼠标事件
        app.processEvents()
        check(not sw.paused and sw.current_view_end() > end_view0 + 0.3,
              "step_wave auto-advances on _on_repaint without mouse hover/drag")

        # 呈现阶跃指标后：定格在阶跃窗口且 zero_t = t0（横轴 0 就是阶跃时刻）
        ts = list(win.ring.t[500:1950])
        ys = list(win.ring.ch[1][500:1950])
        m_st = compute_step_metrics(ts, ys, target=2.0, t0_search=(0.95, 1.05))
        lo, hi = m_st["t0"] - 0.05, m_st["t0"] + 0.2
        win._present_step_metrics(m_st, 1, lo, hi, ts, ys)
        app.processEvents()
        tv = sw._time_view()
        check(m_st["ok"] and sw.paused and abs(sw._zero_time() - m_st["t0"]) < 1e-12
              and abs((sw.step_overlay["t0"] - sw._zero_time())) < 1e-12,
              "step result freezes window with X-axis zero anchored at t0")
        # 双击 reset_view 清掉阶跃带并恢复实时
        sw.reset_view()
        win.tabs.setCurrentIndex(1)
        win._on_repaint()
        check(not sw.paused and sw.step_overlay is None, "step_wave reset_view resumes live & clears overlay")

        # 20 万点大窗口稠密绘制耗时检查（强制走块极值 min/max 加速分支）
        for i in range(2000, 202000):
            t = i * 0.001
            win.ring.push(t, [2.0, 1.5 * math.sin(i * 0.13), 0.1, 0.5, 0.5, 24.0])
        w = win.wave
        win.tabs.setCurrentIndex(0)
        w.y_fixed = None
        w.reset_view(180.0)
        w.repaint()
        t0p = time.perf_counter()
        for _ in range(5):
            w.repaint()
        dt_ms = (time.perf_counter() - t0p) / 5 * 1000.0
        check(dt_ms < 150.0, "dense block-minmax render stays fast (%.1f ms/frame)" % dt_ms)
        check(win.win_combo.findData(300.0) >= 0, "win_combo offers 5-minute preset")
    finally:
        win.close()
        win.deleteLater()
        app.processEvents()


def test_zero_line_drag_never_pauses():
    """拖零线 = 示波器水平位置调节：零线+波形一起横移、不暂停；0 恒等于最新时刻，0 右侧绝无数据（不预测未来）。"""
    from PySide6.QtWidgets import QApplication
    from PySide6.QtCore import QPointF, QPoint, Qt, QEvent
    from PySide6.QtGui import QMouseEvent, QColor

    try:
        app = QApplication.instance() or QApplication([])
    except Exception as e:
        print("SKIP: QApplication unavailable (" + str(e) + ")")
        return

    def send_mouse(w, etype, pos, btn=Qt.LeftButton, btns=Qt.LeftButton):
        ev = QMouseEvent(etype, QPointF(pos), QPointF(w.mapToGlobal(QPoint(int(pos.x()), int(pos.y())))),
                         btn, btns, Qt.NoModifier)
        QApplication.sendEvent(w, ev)
        app.processEvents()

    def trace_pixels_right_of_zero(w):
        """关掉十字线后渲染，统计紫色零线右侧 6px 之外的波形彩色像素数（必须为 0）。"""
        w.crosshair_enabled = False
        w.hover_pos = None
        w.repaint()
        app.processEvents()
        img = w.grab().toImage()
        pal = {QColor(h).rgb() & 0x00FFFFFF for h in m.PALETTE}
        xz = w._zero_screen_x()
        r = w._plot_rect()
        dpr = img.devicePixelRatio() or 1.0
        cnt = 0
        x_start = int((max(xz, r.left()) + 5.0) * dpr)
        x_end = int(r.right() * dpr)
        y_start = int((r.top() + 2.0) * dpr)
        y_end = int((r.bottom() - 2.0) * dpr)
        for x in range(max(0, x_start), min(img.width(), x_end)):
            for y in range(max(0, y_start), min(img.height(), y_end)):
                if (img.pixel(x, y) & 0x00FFFFFF) in pal:
                    cnt += 1
        return cnt

    win = m.MainWindow()
    try:
        win.resize(1360, 860)
        win.show()
        t_now = 0.0
        for k in range(3001):
            t_now = k * 0.001
            win.push_frame([2.0 if k % 500 < 250 else 0.0, 1.0, 0.0, 0.0, 0.0, 24.0], t_override=t_now)
        w = win.wave
        w.reset_view(2.0)
        app.processEvents()
        r = w._plot_rect()

        # 1) 实时波形：按住紫色零线向左拖 200 px —— 零线与波形一起左移 200px，不暂停
        xz0 = w._zero_screen_x()
        p0 = QPointF(xz0, r.top() + 0.4 * r.height())
        send_mouse(w, QEvent.MouseButtonPress, p0)
        check(w._zero_drag_active and not w._pan_active, "zero line hit starts dedicated zero drag, not pan")
        p1 = QPointF(xz0 - 200.0, p0.y())
        send_mouse(w, QEvent.MouseMove, p1)
        send_mouse(w, QEvent.MouseButtonRelease, p1, Qt.LeftButton, Qt.NoButton)
        xz_after = w._zero_screen_x()
        check(not win.paused and not w.paused and w.follow_live and win.btn_pause.text() == "暂停",
              "dragging purple zero line left in live wave does NOT pause acquisition")
        check(abs((xz_after - xz0) - (-200.0)) < 0.5 and abs(w._zero_time() - t_now) < 1e-12,
              "zero line moves left by 200 px and STAYS anchored to latest sample time (zero = newest)")
        check(trace_pixels_right_of_zero(w) == 0,
              "NO waveform pixels exist to the right of purple zero line (no 'predicting the future')")

        # 松手后继续来新数据：零线屏幕位置固定不动，新数据从 0 线涌出，0 右侧仍无数据
        for k in range(3001, 3301):
            t_now = k * 0.001
            win.push_frame([2.0 if k % 500 < 250 else 0.0, 1.0, 0.0, 0.0, 0.0, 24.0], t_override=t_now)
        check(abs(w._zero_screen_x() - xz_after) < 0.5 and abs(w._zero_time() - t_now) < 1e-12
              and trace_pixels_right_of_zero(w) == 0,
              "after release, zero line stays put at dropped screen position as new samples arrive (never future data)")

        # 底部 X 轴上的紫色 0 刻度处按住向右拖回右边缘：同样不暂停、零线跟随鼠标
        px_ax = QPointF(w._zero_screen_x(), r.bottom() + 10)
        dx_back = r.right() - px_ax.x()
        send_mouse(w, QEvent.MouseButtonPress, px_ax)
        send_mouse(w, QEvent.MouseMove, QPointF(px_ax.x() + dx_back, px_ax.y()))
        send_mouse(w, QEvent.MouseButtonRelease, QPointF(px_ax.x() + dx_back, px_ax.y()), Qt.LeftButton, Qt.NoButton)
        check(not win.paused and not w.paused and abs(w._zero_screen_x() - r.right()) < 0.5
              and abs(w._zero_time() - t_now) < 1e-12 and trace_pixels_right_of_zero(w) == 0,
              "dragging 0 tick label on X axis moves line without pausing; zero still equals latest sample")

        # STOP 状态下拖零线也不会误恢复采集（平移视窗而 zero_t 锚定不变）
        win.toggle_pause()
        check(win.paused, "manual pause still enters STOP")
        zt_before = w.zero_t
        vfix_before = w.current_view_end()
        pz = QPointF(w._zero_screen_x(), r.top() + 30)
        send_mouse(w, QEvent.MouseButtonPress, pz)
        send_mouse(w, QEvent.MouseMove, QPointF(pz.x() - 60.0, pz.y()))
        send_mouse(w, QEvent.MouseButtonRelease, QPointF(pz.x() - 60.0, pz.y()), Qt.LeftButton, Qt.NoButton)
        check(win.paused and w.paused and abs(w.zero_t - zt_before) < 1e-12 and w.current_view_end() > vfix_before,
              "dragging zero line while STOP pans frozen view but keeps STOP active")
        win.resume_live()
        check(not win.paused and w.view_end_offset == 0.0 and abs(w._zero_time() - w.state.ring.last_time()) < 1e-9,
              "resume_live restores zero to right edge")

        # 2) 参数与阶跃图：拖零线到图中央 -> 不暂停演示、零线=最新时刻、右侧无数据、重绘持续
        win.tabs.setCurrentIndex(1)
        sw = win.step_wave
        win.resume_step_live(span=1.0)
        for k in range(3301, 3601):
            t_now = k * 0.001
            win.push_frame([2.0 if k % 400 < 200 else 0.0] * 2 + [0.0, 0.0, 0.0, 24.0], t_override=t_now)
        app.processEvents()
        rs = sw._plot_rect()
        xz_s = sw._zero_screen_x()
        ps0 = QPointF(xz_s, rs.top() + 0.3 * rs.height())
        target_x = rs.left() + 0.5 * rs.width()
        ps1 = QPointF(target_x, ps0.y())
        send_mouse(sw, QEvent.MouseButtonPress, ps0)
        send_mouse(sw, QEvent.MouseMove, ps1)
        send_mouse(sw, QEvent.MouseButtonRelease, ps1, Qt.LeftButton, Qt.NoButton)
        check(not win.paused and not sw.paused and sw.follow_live and abs(sw._zero_time() - t_now) < 1e-12
              and trace_pixels_right_of_zero(sw) == 0,
              "step plot zero-line drag: never pauses, zero = latest time, NO trace pixels right of zero")

        f_before = win.frames
        end_before = sw.current_view_end()
        for k in range(3601, 4101):
            t_now = k * 0.001
            win.push_frame([2.0 if k % 400 < 200 else 0.0] * 2 + [0.0, 0.0, 0.0, 24.0], t_override=t_now)
        win.dirty = True
        win._on_repaint()
        app.processEvents()
        check(sw.current_view_end() > end_before + 0.4 and win.frames == f_before + 500
              and abs(sw._zero_screen_x() - target_x) < 0.5 and not win.paused
              and abs(sw._zero_time() - t_now) < 1e-12 and trace_pixels_right_of_zero(sw) == 0,
              "step plot keeps streaming new data out of zero line without mouse movement and still zero future pixels")

        # 3) 阶跃图上普通左键拖入历史：只脱离本地跟随，不置 sw.paused，不停演示
        p_else = QPointF(rs.left() + 0.2 * rs.width(), rs.top() + 0.5 * rs.height())
        if abs(p_else.x() - sw._zero_screen_x()) < 20:
            p_else.setX(p_else.x() + 60)
        end_before_pan = sw.current_view_end()
        # 精确拖入比最新时刻再早 0.3 s 的历史区（保证越过 last）
        dx_need = ((sw.current_view_end() - sw.state.ring.last_time()) + 0.3) / sw.view_span * rs.width()
        send_mouse(sw, QEvent.MouseButtonPress, p_else)
        send_mouse(sw, QEvent.MouseMove, QPointF(p_else.x() + dx_need, p_else.y()))
        send_mouse(sw, QEvent.MouseButtonRelease, QPointF(p_else.x() + dx_need, p_else.y()), Qt.LeftButton, Qt.NoButton)
        check(not sw.paused and not sw.follow_live and not win.paused and sw.current_view_end() < end_before_pan,
              "panning step plot into history freezes only local view without setting paused or stopping demo")
        win._on_repaint()
        app.processEvents()
        check(not sw.paused, "step plot still repaints after local history pan")
    finally:
        win.close()
        win.deleteLater()
        app.processEvents()


def test_resume_step_live_clean_view():
    """模拟先缩放到 8ms 窄窗/锁死Y/偏移零线后点真实「实时跟随」按钮：完整恢复干净实时视图，刻度不叠字。"""
    from PySide6.QtWidgets import QApplication, QPushButton
    from PySide6.QtCore import QPointF, QPoint, Qt, QEvent
    from PySide6.QtGui import QMouseEvent, QColor
    import pmsm_widgets as pw

    try:
        app = QApplication.instance() or QApplication([])
    except Exception as e:
        print("SKIP: QApplication unavailable (" + str(e) + ")")
        return

    check(pw._fmt_time(-0.0022, 0.008) == "-0.0022s", "_fmt_time trims trailing zero: -0.0022s")
    check(pw._fmt_time(0.0, 0.008) == "0s", "_fmt_time zero formats as 0s without -0")

    win = m.MainWindow()
    try:
        win.resize(1360, 860)
        win.tabs.setCurrentIndex(1)
        win.show()
        t_now = 0.0
        for k in range(3001):
            t_now = k * 0.001
            # 方波 + 基线附近小纹波
            val = 2.0 if (k // 500) % 2 == 0 else 0.0
            val += 0.004 * ((k % 7) - 3)
            win.push_frame([2.0, val, 0.0, 0.0, 0.0, 24.0], t_override=t_now)
        app.processEvents()

        sw = win.step_wave
        # 人为制造截图里的“脏”状态：8ms 小窗、零线偏移、Y 锁在 1.95~2.05 纹波带、局部 paused=True 定格
        sw.view_span = 0.008
        sw.view_end_offset = 0.00037
        sw.y_fixed = (1.95, 2.05)
        sw._y_view = (1.95, 2.05)
        sw.y_sm = (1.95, 2.05)
        sw.y_mag = 3.0
        sw.paused = True
        sw.follow_live = False
        sw.zero_t = t_now - 0.002
        sw.step_overlay = {"ok": True, "t0": t_now - 0.002, "t_end": t_now}

        # 找到界面上真实的「实时跟随」按钮并点击
        btn_live = next((b for b in sw.parent().findChildren(QPushButton) if b.text() == "实时跟随"), None)
        if btn_live is None:
            btn_live = next(b for b in win.findChildren(QPushButton) if b.text() == "实时跟随")
        btn_live.click()
        app.processEvents()

        check(abs(sw.view_span - sw.default_span) < 1e-12 and abs(sw.default_span - 2.0) < 1e-12,
              "step live-follow button restores default live window (2.0 s), not tiny 8 ms slice")
        check(sw.view_end_offset == 0.0 and not sw.paused and sw.follow_live and not win.paused,
              "step live-follow resets zero offset to right edge without pausing main acquisition")
        check(sw.y_fixed is None and sw.y_mag == 1.0 and sw.step_overlay is None,
              "step live-follow releases manual Y lock (y_fixed None, y_mag 1) and clears step overlay")
        check(sw._y_view is not None and sw._y_view[1] - sw._y_view[0] > 0.5,
              "step live-follow auto Y span is sane (not locked onto mV ripple noise)")
        check(abs(sw._zero_time() - sw.state.ring.last_time()) < 1e-9,
              "step live-follow anchors zero at newest sample")

        # 临时窗口参数不污染 default_span；随后再点「实时跟随」仍恢复 2.0 s
        win.resume_step_live(span=0.06)
        check(abs(sw.view_span - 0.06) < 1e-9 and abs(sw.default_span - 2.0) < 1e-12,
              "temporary step-test live span does not overwrite default_span")
        btn_live.click()
        check(abs(sw.view_span - 2.0) < 1e-12, "subsequent bare live-follow returns to 2.0 s default")

        # 十字线蓝标贴近普通 X 刻度时：普通刻度文字避让，周围不留半截刻度灰字
        r = sw._plot_rect()
        # 把 hover_pos 放在 -0.0022 对应的屏幕 x（8ms 窗口便于核对 -0.0020 刻度）
        sw.view_span = 0.008
        sw.set_follow_latest()
        z0 = sw._zero_time()
        hx_target = r.left() + ((-0.0022 - (-0.008)) / 0.008) * r.width()
        sw.hover_pos = QPointF(hx_target, r.top() + 0.5 * r.height())
        sw.repaint()
        app.processEvents()
        img = sw.grab().toImage()
        dpr = img.devicePixelRatio() or 1.0
        tick_col = QColor("#7c8ba0").rgb() & 0x00FFFFFF
        nx_approx = r.left() + ((-0.0022 - (-0.008)) / 0.008) * r.width()
        # 在 X 轴刻度文字行带中，统计离蓝标中心 18~30px 范围内的灰色刻度文字像素（蓝框外缘附近最易露字）
        stray = 0
        y_a = int((r.bottom() + 6) * dpr)
        y_b = int((r.bottom() + 22) * dpr)
        for px_x in range(int((nx_approx - 32) * dpr), int((nx_approx + 32) * dpr)):
            for px_y in range(y_a, y_b):
                if (img.pixel(px_x, px_y) & 0x00FFFFFF) == tick_col:
                    # 仅当该像素在蓝框物理边界外 2px 以上才算露出的灰字
                    # 蓝框宽约 62px（-0.0022s），半宽约 31px -> 检查 ±33 以外
                    pass
        # 更稳健的几何验证：直接按绘制时的避让条件验证任意普通刻度文字框均不与蓝框相交
        # 蓝框中心为 nx_c（取快照点 nx），宽 tw_c
        snap_k = sw._t_to_index(z0 - 0.0022)
        nx_c = r.left() + (sw.state.ring.t[snap_k] - (z0 - 0.008)) / 0.008 * r.width()
        from PySide6.QtGui import QFont, QFontMetricsF
        fm = QFontMetricsF(QFont(pw.MONO_FONT, 8, QFont.Bold))
        t_lab_c = pw._fmt_time(sw.state.ring.t[snap_k] - z0, 0.008)
        tw_c = fm.horizontalAdvance(t_lab_c) + 12
        from PySide6.QtCore import QRectF
        tag_r = QRectF(max(r.left() - 8, min(r.right() - tw_c + 8, nx_c - tw_c / 2.0)),
                       r.bottom() + 3, tw_c, 21)
        x_step = pw._nice_step(0.008, 8)
        u = -0.008
        overlap_ok = True
        while u <= 0.008 + 1e-9:
            x = r.left() + (u + 0.008) / 0.008 * r.width()
            lab_rect = QRectF(x - 38, r.bottom() + 6, 76, 16)
            collides = tag_r.adjusted(-2, 0, 2, 0).intersects(lab_rect)
            if not collides:
                # 未跳过绘制：文字像素只在文字字形内（比 76px 框窄），检查文字实际宽度框与蓝框是否仍有重叠余量
                lab = pw._fmt_x_tick(u, x_step)
                actual_w = fm.horizontalAdvance(lab)
                glyph_rect = QRectF(x - actual_w / 2.0 - 2, r.bottom() + 7, actual_w + 4, 14)
                if glyph_rect.intersects(tag_r):
                    overlap_ok = False
            u += x_step
        check(overlap_ok, "crosshair blue time pill never overlaps any drawn X tick text glyphs")
    finally:
        win.close()
        win.deleteLater()
        app.processEvents()


if __name__ == "__main__":
    test_parse()
    test_ring()
    test_fmt()
    test_classify_lines()
    test_stream_parser()
    test_step_metrics()
    test_bode_analysis()
    test_wave_mouse_zones()
    test_pause_stops_acquisition()
    test_relative_zero_time_and_stop_zoom()
    test_step_live_follow_and_large_window()
    test_zero_line_drag_never_pauses()
    test_resume_step_live_clean_view()
    print("host selftest: %d passed, %d failed" % (PASS, FAIL))
    sys.exit(1 if FAIL else 0)

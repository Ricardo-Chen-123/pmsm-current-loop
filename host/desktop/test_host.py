# -*- coding: utf-8 -*-
"""
上位机核心逻辑自测（不需要串口/窗口）：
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
    # 全 NaN 补齐通道不应影响有效通道
    check(r.ch[0] == [1.0, 2.0, 4.0] and r.ch[1][1] == 3.0, "old channels unchanged")
    r.reset()
    check(len(r) == 0 and r.ch == [] and r.nan == [], "reset clears ring")
    r.push(0.0, [1.0])
    check(len(r.t) == 1 and len(r.ch) == 1 and r.ch[0] == [1.0], "push after reset")
    # 裁剪：超过 MAX_RING 后各通道仍等长，且 NaN 计数正确
    r2 = m.Ring()
    total = m.MAX_RING + 20000
    for i in range(total):
        r2.push(i * 1e-4, [float(i), float("nan") if i % 7 == 0 else 1.0])
    check(len(r2.t) <= m.MAX_RING and len(r2.t) > m.MAX_RING - 16384, "ring keeps bounded length")
    check(len(r2.ch[0]) == len(r2.t) and len(r2.ch[1]) == len(r2.t), "trimmed channels same length")
    check(sum(1 for v in r2.ch[1] if v != v) == r2.nan[1], "nan count matches after trim")
    check(r2.ch[0][0] == float(total - len(r2.t)), "trim drops oldest samples")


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


if __name__ == "__main__":
    test_parse()
    test_ring()
    test_fmt()
    test_classify_lines()
    test_stream_parser()
    test_step_metrics()
    test_bode_analysis()
    print("host selftest: %d passed, %d failed" % (PASS, FAIL))
    sys.exit(1 if FAIL else 0)

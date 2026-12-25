# -*- coding: utf-8 -*-
"""
上位机核心逻辑自测（不需要串口/窗口）：
    python test_host.py
覆盖：协议解析、环形缓冲（通道扩展补齐/NaN 计数/裁剪/清空）、数值格式化。
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pmsm_host as m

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


if __name__ == "__main__":
    test_parse()
    test_ring()
    test_fmt()
    print("host selftest: %d passed, %d failed" % (PASS, FAIL))
    sys.exit(1 if FAIL else 0)

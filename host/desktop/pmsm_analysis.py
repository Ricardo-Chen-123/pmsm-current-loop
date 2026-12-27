# -*- coding: utf-8 -*-
"""
pmsm_analysis.py — 上位机纯逻辑层（不依赖 PySide6 / 串口，可在 PC 直接单测）

包含：
- 环形多通道缓存 Ring
- ASCII 行解析 parse_line / 行分类 classify_line（日志、PARAM 回执、遥测、错误分离）
- JustFloat 二进制 + ASCII 混合字节流解析器 StreamParser / encode_justfloat
- 阶跃响应指标 compute_step_metrics（超调 σ%、上升 tr(10-90%)、调节 ts(±2%)、峰值 tp、纹波）
- 电流环离散模型与扫频 DFT（与 simulation/scripts/sweep_dft.py 同一递推与 z 域公式）
- 频响反推 analyze_frf：由 T 反推 L=T/(1-T)，算 PM/GM/带宽/等效延时/Ms，及 S/CS/PS 四通道
"""
import cmath
import csv
import math
import re
import struct
from array import array
from bisect import bisect_left, bisect_right

MAX_RING = 3600000        # 10 kHz 满速下约 6 分钟（裁剪最低点仍 > 5.5 min），低采样率下可存数小时
RING_BLOCK = 128          # 块级 min/max 摘要块长：大范围抽稀时只做块摘要与边界小片段比较
MAX_REC = 300000
DEFAULT_NAMES = ["iq_ref", "iq", "id", "ia", "ib", "vbus"]
PALETTE = ["#38bdf8", "#f472b6", "#4ade80", "#facc15", "#a78bfa",
           "#fb923c", "#2dd4bf", "#f87171", "#e879f9", "#93c5fd"]

# JustFloat 帧尾：小端 IEEE754 +Inf (0x7F800000)
JF_TAIL = b"\x00\x00\x80\x7f"
MAX_BIN_CH = 64

# 板端 Cfg_Validate 默认参考范围（与 User/config/config.c 一致）
PARAM_SPECS = {
    # 命令名: (显示名, 默认, 最小, 最大, 步长, 单位)
    "Kp": ("q 轴 Kp", 0.5027, 0.0, 10.0, 0.01, ""),
    "Ki": ("q 轴 Ki", 1508.0, 0.0, 10000.0, 10.0, ""),
    "Kpd": ("d 轴 Kp", 0.5027, 0.0, 10.0, 0.01, ""),
    "Kid": ("d 轴 Ki", 1508.0, 0.0, 10000.0, 10.0, ""),
    "Ilim": ("电流限幅", 10.0, 0.5, 25.0, 0.5, "A"),
}


# ----------------------------------------------------------------------------
# 环形数据缓冲
# ----------------------------------------------------------------------------
class Ring:
    """按时间递增的多通道环形缓冲（array('d') 紧凑存储 + 块级极值摘要）。
    各通道数组长度始终与时间轴一致；bmin/bmax 按样本块（128 点）存非 NaN 极值，
    全 NaN 块为 (inf, -inf)，供 5 分钟级大窗口快速精确抽稀，避免 Python 逐点 min/max 卡顿。"""

    BLOCK = RING_BLOCK

    def __init__(self, max_len=None):
        self.max_len = int(max_len) if max_len else MAX_RING
        self.t = array("d")
        self.ch = []
        self.nan = []
        self.bmin = []
        self.bmax = []
        self.frames = 0

    def ensure(self, n):
        while len(self.ch) < n:
            self.ch.append(array("d"))
            self.nan.append(0)
            self.bmin.append(array("d"))
            self.bmax.append(array("d"))

    def _rebuild_blocks(self, c):
        a = self.ch[c]
        B = self.BLOCK
        bm, bx = array("d"), array("d")
        for i in range(0, len(a), B):
            seg = [v for v in a[i:i + B] if v == v]
            bm.append(min(seg) if seg else float("inf"))
            bx.append(max(seg) if seg else float("-inf"))
        self.bmin[c] = bm
        self.bmax[c] = bx

    def push(self, t, vals):
        n_old = len(self.t)
        self.ensure(len(vals))
        nch = len(self.ch)
        B = self.BLOCK
        for c in range(nch):
            a = self.ch[c]
            gap = n_old - len(a)
            if gap > 0:
                a.extend([float("nan")] * gap)
                self.nan[c] = self.nan[c] + gap
                self._rebuild_blocks(c)
        self.t.append(t)
        bi = n_old // B
        for c in range(nch):
            v = vals[c] if c < len(vals) else float("nan")
            self.ch[c].append(v)
            bm, bx = self.bmin[c], self.bmax[c]
            if bi >= len(bm):
                bm.append(float("inf"))
                bx.append(float("-inf"))
            if v == v:
                if v < bm[bi]:
                    bm[bi] = v
                if v > bx[bi]:
                    bx[bi] = v
            else:
                self.nan[c] = self.nan[c] + 1
        self.frames += 1
        if len(self.t) > self.max_len:
            # 裁剪长度严格取 BLOCK 整数倍，保证块极值索引与样本下标始终对齐
            k = max(B, (self.max_len // 16) // B * B)
            k = min(k, len(self.t))
            nb = k // B
            del self.t[:k]
            for c in range(nch):
                a = self.ch[c]
                dead = sum(1 for v in a[:k] if v != v)
                del a[:k]
                self.nan[c] = self.nan[c] - dead
                del self.bmin[c][:nb]
                del self.bmax[c][:nb]

    def reset(self):
        self.t = array("d")
        self.ch = []
        self.nan = []
        self.bmin = []
        self.bmax = []
        self.frames = 0

    def __len__(self):
        return len(self.t)

    def last_time(self):
        return self.t[-1] if self.t else 0.0

    def slice(self, t_start, t_end, ch):
        """返回 [t_start, t_end] 内的 (ts, ys) 列表副本（用于离线指标计算）。"""
        i0 = bisect_left(self.t, t_start)
        i1 = bisect_right(self.t, t_end)
        arr = self.ch[ch] if ch < len(self.ch) else []
        ts = list(self.t[i0:i1])
        ys = list(arr[i0:min(i1, len(arr))])
        n = min(len(ts), len(ys))
        return ts[:n], ys[:n]


# ----------------------------------------------------------------------------
# 格式化与 ASCII 协议解析
# ----------------------------------------------------------------------------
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


def fmt_param(x):
    if x is None or x != x:
        return "nan"
    return ("%.6g" % x)


def parse_names(text):
    arr = [s.strip() for s in re.split(r"[,，\s]+", text) if s.strip()]
    return arr or ["ch0"]


def _is_nan_token(s):
    return s.lower() in ("nan", "-nan", "+nan")


def _to_float(s):
    if _is_nan_token(s):
        return float("nan")
    return float(s)


def parse_line(line):
    """返回 ('vals', [..]) / ('named', {name: val}) / None / 'error'（保持旧接口兼容）。"""
    line = (line or "").strip()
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
            try:
                num = _to_float(v)
            except ValueError:
                return "error"
            out[k] = num
        return ("named", out) if out else None
    vals = []
    for s in line.replace(";", ",").split(","):
        s = s.strip()
        if not s:
            continue
        try:
            vals.append(_to_float(s))
        except ValueError:
            return "error"
    return ("vals", vals) if vals else None


def _parse_kv_pairs(text):
    """解析 'Kp=0.5 Ki=1000' 或 'Kp=0.5,Ki=1000' -> dict(str->float)，非数值返回 None。"""
    out = {}
    for tok in re.split(r"[,，\s]+", (text or "").strip()):
        if not tok or "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        k, v = k.strip(), v.strip()
        if not k:
            continue
        try:
            out[k] = _to_float(v)
        except ValueError:
            return None
    return out


def classify_line(line):
    """把一行 ASCII 文本归类，避免把 BOOT OK / state=IDLE / PARAM 回执计为解析错误或波形通道。

    返回 (kind, payload)：
      ('vals', [..]) ('named', {..}) ('log', 原文) ('param', {..})
      ('pong', {..}) ('sweep', {..}) ('sweep_status', 原文) ('state', 状态名)
      ('error', 原文) ('ignore', None)
    """
    raw = (line or "").strip()
    if not raw:
        return ("ignore", None)
    body = raw[1:].strip() if raw[0] in "$>" and len(raw) > 1 else raw

    upper = body.upper()
    if upper.startswith("PARAM ") or upper == "PARAM":
        d = _parse_kv_pairs(body[5:])
        return ("param", d) if d else ("error", raw)
    if upper.startswith("PONG"):
        kv = re.findall(r"(\w+)=([^\s,]+)", body[4:])
        d = {k: v for k, v in kv}
        st = d.get("state")
        if st:
            d["state"] = st
        return ("pong", d)
    if upper.startswith("SWEEP_PT ") or upper.startswith("SWEEP,"):
        # 支持 SWEEP_PT f=10,mag_db=-0.2,phase_deg=-5 或 SWEEP,f,mag_db,phase_deg
        rest = body[8:] if upper.startswith("SWEEP_PT ") else body[5:]
        kv = _parse_kv_pairs(rest.replace(",", " "))
        if kv and "f" in kv:
            return ("sweep", kv)
        parts = [s.strip() for s in rest.split(",") if s.strip()]
        if len(parts) >= 3:
            try:
                f, m, p = float(parts[0]), float(parts[1]), float(parts[2])
                return ("sweep", {"f": f, "mag_db": m, "phase_deg": p})
            except ValueError:
                pass
        return ("error", raw)
    if upper.startswith("SWEEP"):
        return ("sweep_status", raw)
    if upper.startswith("ERR") or upper in ("OK", "ACK") or upper.startswith("ACK ") or upper.startswith("OK "):
        return ("log", raw)
    if upper.startswith("STEP"):
        # STEP OK t0=... 或 STEP DONE 之类的回执，不进波形
        if parse_line(body) in (None, "error"):
            return ("log", raw)

    # state=IDLE 这种值非数字的键值行视为状态/日志，而不是解析错误
    if "=" in body or ":" in body:
        kv_valid_numeric = True
        looks_kv = False
        for item in body.split(","):
            item = item.strip()
            if not item:
                continue
            sep = "=" if "=" in item else ":"
            if sep not in item:
                kv_valid_numeric = False
                break
            k, v = item.split(sep, 1)
            k, v = k.strip(), v.strip()
            if not re.match(r"^[A-Za-z_]\w*$", k):
                kv_valid_numeric = False
                break
            looks_kv = True
            if _is_nan_token(v):
                continue
            try:
                float(v)
            except ValueError:
                # 状态类字段：state / faults?（faults 非数字也算状态）/ mode / status
                return ("log", raw)
        if looks_kv and kv_valid_numeric:
            r = parse_line(body)
            if r and r[0] == "named":
                return ("named", r[1])

    r = parse_line(raw)
    if r is None:
        # 纯文本（如 BOOT OK、PMSM current loop...）进日志
        return ("log", raw)
    if r == "error":
        # 若只是含字母的普通提示行（例如 "hello world"）也进日志；只有长得像数据帧的才计错误
        if re.match(r"^[A-Za-z#\[].*", body) and not re.match(r"^[A-Za-z_]\w*\s*=", body):
            return ("log", raw)
        return ("error", raw)
    return (r[0], r[1])


def encode_justfloat(vals):
    vals = list(vals)
    return struct.pack("<%df" % len(vals), *[float(v) for v in vals]) + JF_TAIL


class StreamParser:
    """混合字节流解析：同时处理 JustFloat 二进制帧与以 \\n 结尾的 ASCII 行。

    用法：parser.feed(bytes_chunk) -> 返回事件列表 [(kind, payload), ...]，
    与 classify_line 的事件类型一致（'vals' 对应 JustFloat 多通道浮点帧）。
    对二进制浮点内部恰好包含 0x0A ('\\n') 字节的情况做了防护：
    优先尝试以帧尾为锚点匹配整帧，匹配成功后再切分文本，不会把 float 字节误当换行。
    """

    def __init__(self, max_ch=MAX_BIN_CH):
        self.buf = bytearray()
        self.max_ch = max_ch
        self.bin_ch = 0          # 锁定的 JustFloat 通道数（0 表示尚未锁定）
        self.frame_errors = 0    # 帧对齐失败次数

    def reset(self):
        self.buf.clear()
        self.bin_ch = 0

    def _unpack(self, s):
        return list(struct.unpack("<%df" % ((len(s)) // 4), bytes(s)))

    @staticmethod
    def _emit_text(raw_bytes, out):
        for part in bytes(raw_bytes).split(b"\n"):
            p = part.strip(b"\r \t\x00")
            if not p:
                continue
            # 含不可打印控制字符（非换行/制表）说明是未对齐的二进制碎片，不计文本解析错误
            if any(b < 0x20 and b not in (0x09, 0x0D, 0x0A) for b in p):
                continue
            out.append(classify_line(p.decode("utf-8", "ignore")))

    def feed(self, data):
        """喂入任意大小的字节块，返回事件列表。

        核心原则：一旦锁定通道数 N，只在精确偏移 pos+4N 处检查帧尾，绝不在帧体内部找 \\n 切分
        （因为 float 字节完全可能等于 '\\n' 或任意 ASCII 字母）。两帧之间夹的文本行会让精确
        偏移处的帧尾校验失败，这时才按 '\\n' 提取一行文本并重新对齐到下一帧起点。
        """
        if data:
            self.buf.extend(data)
        out = []
        pos = 0
        buf = self.buf
        n_total = len(buf)
        while pos < n_total:
            if self.bin_ch > 0:
                frame_len = 4 * self.bin_ch
                tail_off = pos + frame_len
                if tail_off + 4 > n_total:
                    # 字节尚未攒够一个完整二进制帧，先等后续数据，不提前切文本
                    break
                if bytes(buf[tail_off:tail_off + 4]) == JF_TAIL:
                    out.append(("vals", self._unpack(buf[pos:tail_off])))
                    pos = tail_off + 4
                    continue
                # 精确偏移处不是帧尾：说明这里夹着文本日志行（或未同步垃圾），按行提取
                nl = buf.find(b"\n", pos)
                if nl != -1:
                    self._emit_text(buf[pos:nl], out)
                    pos = nl + 1
                    continue
                # 没有换行但精确偏移不是帧尾：可能是帧头中途丢字节，尝试在附近找下一个合法帧尾重锁
                t = buf.find(JF_TAIL, pos)
                if t != -1 and t < pos + frame_len + 4 + self.max_ch * 4:
                    pos = t + 4
                    self.bin_ch = 0
                    self.frame_errors += 1
                    continue
                break

            # ---- 尚未锁定通道数：按帧尾搜索做初始对齐 ----
            t = buf.find(JF_TAIL, pos)
            if t == -1:
                nl = buf.find(b"\n", pos)
                if nl != -1 and nl > pos and self._is_printable_ascii(buf[pos:nl]):
                    self._emit_text(buf[pos:nl], out)
                    pos = nl + 1
                    continue
                if n_total - pos > 4096:
                    pos = n_total - 2048
                    self.frame_errors += 1
                break

            span = t - pos
            if 4 <= span <= 4 * self.max_ch and span % 4 == 0:
                s = pos
            else:
                # 帧前紧贴 ASCII 日志行：找最近的 '\n' 使剩余部分恰为 4 的倍数个 float
                s = None
                k = buf.rfind(b"\n", pos, t)
                while k != -1:
                    cand = k + 1
                    rem = t - cand
                    if 4 <= rem <= 4 * self.max_ch and rem % 4 == 0:
                        s = cand
                        break
                    k = buf.rfind(b"\n", pos, k)
                if s is None:
                    nl = buf.find(b"\n", pos)
                    if nl != -1 and nl < t and self._is_printable_ascii(buf[pos:nl]):
                        self._emit_text(buf[pos:nl], out)
                        pos = nl + 1
                        continue
                    self.frame_errors += 1
                    pos = t + 4
                    continue

            if s > pos:
                self._emit_text(buf[pos:s].rstrip(b"\r\n"), out)
            vals = self._unpack(buf[s:t])
            self.bin_ch = len(vals)
            out.append(("vals", vals))
            pos = t + 4

        if pos > 0:
            del buf[:pos]
        return [e for e in out if e[0] != "ignore"]

    @staticmethod
    def _is_printable_ascii(bs):
        for b in bytes(bs):
            if b == 0x0D or b == 0x09:
                continue
            if b < 0x20:
                return False
        return True


# ----------------------------------------------------------------------------
# 阶跃响应指标（纯函数，可单测）
# ----------------------------------------------------------------------------
def compute_step_metrics(ts, ys, t0=None, target=None, band_frac=0.02, t0_search=None):
    """计算阶跃响应指标。返回 dict，无法计算时 ok=False 并带 reason。

    约定：
      y0    = 阶跃前基线均值
      yss   = 末段 15% 均值（稳态值）
      delta = yss - y0
      超调 σ% = max(0, (ymax - yss) / |delta|) * 100   （下降阶跃取 ymin 对称处理）
      tr    = 10% -> 90% 线性插值时间（s）
      tp    = 峰值时间（s，自 t0 起）
      ts    = 进入 yss ± band_frac*|delta| 后不再越出的时间（自 t0 起）；未稳定返回 nan
      ess   = target - yss（仅在传入 target 时给出，否则 nan）
      ripple_pp = 稳态窗口内最大峰峰值
    """
    res = {"ok": False, "reason": ""}
    pairs = [(float(t), float(y)) for t, y in zip(ts, ys)
             if math.isfinite(t) and math.isfinite(y)]
    if len(pairs) < 12:
        res["reason"] = "有效点数不足（少于 12 点）"
        return res
    pairs.sort(key=lambda p: p[0])
    tt = [p[0] for p in pairs]
    yy = [p[1] for p in pairs]
    n = len(tt)
    t_first, t_last = tt[0], tt[-1]
    if t_last - t_first <= 1e-9:
        res["reason"] = "时间跨度太小"
        return res

    if t0 is None:
        # 自动寻找最大跳变沿；若给定 t0_search=(lo,hi) 则只在该时间窗内搜索（防止周期方波干扰手动阶跃定位）
        best_i, best_d = 1, 0.0
        lo_i = max(1, int(n * 0.02))
        hi_i = min(n - 2, int(n * 0.9))
        if t0_search is not None:
            cand = [i for i in range(1, n) if t0_search[0] <= tt[i] <= t0_search[1]]
            if cand:
                lo_i, hi_i = cand[0], cand[-1]
        for i in range(lo_i, hi_i + 1):
            d = abs(yy[i] - yy[i - 1])
            if d > best_d:
                best_d, best_i = d, i
        # 回溯到上升沿起点（最后一个仍处于基线附近的采样点），避免 t0 落在跳变之后导致 10%/90% 漏检
        ref_slice = yy[max(0, lo_i - max(20, n // 10)):max(1, lo_i)]
        y_base_est = sum(ref_slice) / len(ref_slice) if ref_slice else yy[0]
        local_pk = max(yy[max(0, best_i - 5):min(n, best_i + 15)],
                       key=lambda v: abs(v - y_base_est))
        amp_est = local_pk - y_base_est
        if abs(amp_est) > 1e-9:
            j = best_i
            while j > 1 and abs(yy[j] - y_base_est) > 0.02 * abs(amp_est):
                j -= 1
            t0 = tt[j]
        else:
            t0 = tt[max(0, best_i - 1)]

    # 阶跃前基线：取 [t0 - 0.2*post_span, t0) 内的点，若太少退化为 t0 之前全部点
    post_pts = [y for t, y in zip(tt, yy) if t >= t0]
    pre_pts = [y for t, y in zip(tt, yy) if t < t0]
    if not post_pts:
        res["reason"] = "t0 之后没有数据"
        return res
    post_span = max(1e-9, tt[-1] - t0)
    pre_win = [y for t, y in zip(tt, yy) if t0 - max(0.05 * post_span, (t_last - t_first) * 0.02) <= t < t0]
    if not pre_win:
        pre_win = pre_pts[-min(len(pre_pts), 20):] if pre_pts else post_pts[:max(1, len(post_pts) // 20)]
    y0 = sum(pre_win) / len(pre_win)

    tail_n = max(5, n // 7)
    tail_y = yy[-tail_n:]
    yss = sum(tail_y) / len(tail_y)
    delta = yss - y0
    if abs(delta) < 1e-9:
        res["reason"] = "稳态变化量接近 0，未检测到阶跃"
        res.update({"t0": t0, "y0": y0, "yss": yss})
        return res

    sign = 1.0 if delta > 0 else -1.0
    peak_ext = yss
    t_peak = t0
    crossed_10 = None
    crossed_90 = None
    level10 = y0 + 0.1 * delta
    level90 = y0 + 0.9 * delta
    for i in range(1, n):
        t = tt[i]
        if t < t0:
            continue
        y_prev, y_cur = yy[i - 1], yy[i]
        # 峰值（从 t0 起搜索）
        if (sign > 0 and y_cur > peak_ext) or (sign < 0 and y_cur < peak_ext):
            peak_ext = y_cur
            t_peak = t
        # 10% 与 90% 首次越线（从阈值未越过侧跨到越过侧，线性插值）
        if crossed_10 is None and (y_prev - level10) * sign <= 0 and (y_cur - level10) * sign >= 0:
            frac = 0.0 if y_cur == y_prev else (level10 - y_prev) / (y_cur - y_prev)
            crossed_10 = tt[i - 1] + frac * (t - tt[i - 1])
        if crossed_90 is None and (y_prev - level90) * sign <= 0 and (y_cur - level90) * sign >= 0:
            frac = 0.0 if y_cur == y_prev else (level90 - y_prev) / (y_cur - y_prev)
            crossed_90 = tt[i - 1] + frac * (t - tt[i - 1])
    tr = (crossed_90 - crossed_10) if (crossed_10 is not None and crossed_90 is not None) else float("nan")

    overshoot = max(0.0, (peak_ext - yss) * sign / abs(delta)) * 100.0

    band = band_frac * abs(delta)
    lo, hi = yss - band, yss + band
    last_out = None
    for i in range(n - 1, -1, -1):
        if tt[i] < t0:
            break
        if yy[i] < lo or yy[i] > hi:
            last_out = i
            break
    ts_settle = float("nan")
    if last_out is None:
        ts_settle = 0.0
    elif last_out + 1 < n:
        ts_settle = tt[last_out + 1] - t0

    ess = (target - yss) if target is not None else float("nan")
    ripple_pp = max(tail_y) - min(tail_y)
    res.update({
        "ok": True, "t0": t0, "y0": y0, "yss": yss, "delta": delta,
        "ext": peak_ext, "t_peak": t_peak, "tp": max(0.0, t_peak - t0),
        "t10": crossed_10, "t90": crossed_90, "tr": tr, "ts": ts_settle,
        "overshoot": overshoot, "ess": ess, "ripple_pp": ripple_pp,
        "band_lo": lo, "band_hi": hi, "t_end": tt[-1],
    })
    return res


# ----------------------------------------------------------------------------
# 电流环离散模型与频域分析（与 simulation/scripts/sweep_dft.py 一致）
# ----------------------------------------------------------------------------
def plant_ab(l_h, r_ohm, ts_s):
    a = math.exp(-r_ohm * ts_s / l_h)
    return a, (1.0 - a) / r_ohm


def controller_c(f_hz, kp, ki, ts_s):
    z = cmath.exp(1j * 2.0 * math.pi * f_hz * ts_s)
    return kp + ki * ts_s / (z - 1.0)


def analytic_L(f_hz, kp, ki, r_ohm, l_h, ts_s):
    z = cmath.exp(1j * 2.0 * math.pi * f_hz * ts_s)
    a, b = plant_ab(l_h, r_ohm, ts_s)
    c = controller_c(f_hz, kp, ki, ts_s)
    p = b / (z * (z - a))
    return c * p


def analytic_T(f_hz, kp, ki, r_ohm, l_h, ts_s):
    lw = analytic_L(f_hz, kp, ki, r_ohm, l_h, ts_s)
    return lw / (1.0 + lw)


class DemoCurrentLoop:
    """q 轴简化电流环仿真模型（与 sweep_dft.run_point 递推完全一致，另加输出电压饱和抗积分饱和）。

    e_k = ref_k - y_k
    I_k = I_{k-1} + Ki*Ts*e_{k-1}
    u_k = clamp(Kp*e_k + I_k, -u_max, u_max)
    y_{k+1} = a*y_k + b*u_{k-1}
    """

    def __init__(self, kp=0.5027, ki=1508.0, r_ohm=0.30, l_h=1e-4, ts_s=1e-4, u_max=12.0):
        self.kp, self.ki = float(kp), float(ki)
        self.r, self.l, self.ts, self.u_max = float(r_ohm), float(l_h), float(ts_s), float(u_max)
        self.a, self.b = plant_ab(self.l, self.r, self.ts)
        self.reset()

    def reset(self):
        self.y = 0.0
        self.integ = 0.0
        self.ep = 0.0
        self.up = 0.0

    def step(self, ref, enable=True):
        if not enable:
            # 停机/关 PWM 等效：逆变器输出电压指令置 0，积分器清零，电流按 RL 自然衰减
            y_next = self.a * self.y
            self.integ = 0.0
            self.ep = 0.0
            self.up = 0.0
            self.y = y_next
            return y_next
        e = ref - self.y
        integ_new = self.integ + self.ki * self.ts * self.ep
        u_unsat = self.kp * e + integ_new
        u = max(-self.u_max, min(self.u_max, u_unsat))
        # 反算抗饱和：饱和时积分器回退到刚好维持饱和电压的位置，避免深饱和超调
        integ_commit = integ_new if abs(u_unsat - u) < 1e-12 else (u - self.kp * e)
        y_next = self.a * self.y + self.b * self.up
        self.integ = integ_commit
        self.ep = e
        self.up = u
        self.y = y_next
        return y_next


def sim_step_trace(amp, base=0.0, kp=0.5027, ki=1508.0, r_ohm=0.30, l_h=1e-4,
                   ts_s=1e-4, duration_s=0.6, sample_every=10, u_max=12.0):
    """仿真一次电流阶跃响应，返回 (t_list, y_list, ref_list)（用于离线指标验证/演示导出）。"""
    m = DemoCurrentLoop(kp=kp, ki=ki, r_ohm=r_ohm, l_h=l_h, ts_s=ts_s, u_max=u_max)
    n_total = int(round(duration_s / ts_s))
    ts, ys, rs = [], [], []
    t = 0.0
    for k in range(n_total):
        ref = base if k < (0.05 * n_total) else amp
        y = m.step(ref)
        t += ts_s
        if k % sample_every == 0:
            ts.append(t)
            ys.append(y)
            rs.append(ref)
    return ts, ys, rs


def sim_sweep_point(f_hz, amp=0.1, m_cyc=8, settle_s=0.02, kp=0.5027, ki=1508.0,
                    r_ohm=0.30, l_h=1e-4, ts_s=1e-4, u_max=12.0, qy=0.0, qu=0.0):
    """单频点 d 轴/参考正弦注入 + 单点同步 DFT（与 sweep_dft.run_point 同递推）。

    为与现有 Python 仿真版兼容，默认不做量化（qy=qu=0）；传入 qy/qu 可复现量化误差预算实验。
    返回 (T_complex, f_actual)。
    """
    m = DemoCurrentLoop(kp=kp, ki=ki, r_ohm=r_ohm, l_h=l_h, ts_s=ts_s, u_max=u_max)
    # sweep_dft.py 原版模型不带饱和（小信号注入 amp=0.1 也不会碰到 u_max=12V）；
    # 小信号下 integ_commit 与 integ_new 完全等价，结果一致。
    a, b = m.a, m.b
    kp_c, ki_c = m.kp, m.ki
    n_st = max(1, int(round(settle_s / ts_s)))
    n_c = max(4, int(round(m_cyc / (f_hz * ts_s))))
    f_act = m_cyc / (n_c * ts_s)
    w = 2.0 * math.pi * f_act

    y = 0.0
    integ = 0.0
    ep = 0.0
    up = 0.0
    t = 0.0
    for _ in range(n_st):
        ref = amp * math.sin(w * t)
        yq = round(y / qy) * qy if qy else y
        e = ref - yq
        integ = integ + ki_c * ts_s * ep
        u = kp_c * e + integ
        if qu:
            u = round(u / qu) * qu
        y_next = a * y + b * up
        ep = e
        up = u
        y = y_next
        t += ts_s

    # 与 sweep_dft.py 窗口对齐：从第 n_st-1 个状态起取 n_c 个样本（即 t = n_st*Ts ...）
    y_sum = 0j
    x_sum = 0j
    y_cur = y
    e_prev = ep
    u_prev = up
    integ_c = integ
    for j in range(n_c):
        # 采样时刻 ts = (n_st + j)*ts_s（即 y_{k+1} 对应时刻）
        ts_now = (n_st + j) * ts_s
        ph = cmath.exp(-2j * math.pi * f_act * ts_now)
        ref_now = amp * math.sin(w * ts_now)
        y_sum += y_cur * ph
        x_sum += ref_now * ph

        # 推进一步状态（为下一个样本准备 y_{k+1}），步控制输入参考在 tk = ts_now 时刻取值
        tk = ts_now
        ref_k = amp * math.sin(w * tk)
        yq = round(y_cur / qy) * qy if qy else y_cur
        ek = ref_k - yq
        integ_c = integ_c + ki_c * ts_s * e_prev
        uk = kp_c * ek + integ_c
        if qu:
            uk = round(uk / qu) * qu
        y_next = a * y_cur + b * u_prev
        e_prev = ek
        u_prev = uk
        y_cur = y_next
    _ = t
    if abs(x_sum) < 1e-30:
        return 0j, f_act
    return y_sum / x_sum, f_act


def make_log_freqs(f0, f1, count):
    f0 = max(1e-3, float(f0))
    f1 = max(f0 * 1.001, float(f1))
    count = max(2, int(count))
    return [f0 * (f1 / f0) ** (i / (count - 1)) for i in range(count)]


def run_sim_sweep(freqs, amp=0.1, m_cyc=8, settle_s=0.02, kp=0.5027, ki=1508.0,
                  r_ohm=0.30, l_h=1e-4, ts_s=1e-4, u_max=12.0, qy=0.0, qu=0.0,
                  progress_cb=None, cancel_fn=None):
    """逐点仿真扫频，返回 [(fe, T_complex, dB, phase_deg_unwrapped), ...]（与 sweep_dft.sweep 同格式）。"""
    raw = []
    total = len(freqs)
    for i, f in enumerate(freqs):
        if cancel_fn and cancel_fn():
            break
        tc, fe = sim_sweep_point(f, amp=amp, m_cyc=m_cyc, settle_s=settle_s, kp=kp, ki=ki,
                                 r_ohm=r_ohm, l_h=l_h, ts_s=ts_s, u_max=u_max, qy=qy, qu=qu)
        db = 20.0 * math.log10(abs(tc)) if abs(tc) > 0 else -300.0
        ph = math.degrees(cmath.phase(tc))
        raw.append((fe, tc, db, ph))
        if progress_cb:
            progress_cb(i + 1, total, fe)
    phu = unwrap_deg([r[3] for r in raw]) if raw else []
    return [(r[0], r[1], r[2], p) for r, p in zip(raw, phu)]


def unwrap_deg(phases):
    if not phases:
        return []
    out = [float(phases[0])]
    for p in phases[1:]:
        d = (float(p) - out[-1] + 180.0) % 360.0 - 180.0
        out.append(out[-1] + d)
    return out


def _interp_x_at_y(xs, ys, y_target):
    """在单调/非单调序列 ys 中找 ys 与 y_target 的所有交点横坐标 xs（线性插值）。"""
    out = []
    for i in range(len(xs) - 1):
        y0, y1 = ys[i], ys[i + 1]
        if y0 == y_target:
            out.append(xs[i])
        elif (y0 - y_target) * (y1 - y_target) < 0 or y1 == y_target:
            if y1 != y0:
                frac = (y_target - y0) / (y1 - y0)
                out.append(xs[i] + frac * (xs[i + 1] - xs[i]))
    return out


def analyze_frf(rows, kp=0.5027, ki=1508.0, ts_s=1e-4, derot_ts=0.0):
    """输入 [(freq_hz, T_complex), ...] 或 [(freq, mag_db, phase_unwrapped_deg), ...]，反推并计算稳定裕度。

    公式（最小相位/标准单位负反馈假设）：
      T_corr = T_meas * exp(+j*w*derot_ts*Ts)   （去旋转补偿额外纯延时滞后，默认 0 不补偿）
      L = T_corr/(1 - T_corr),  S = 1 - T_corr,  CS = C*S,  PS = T_corr/C
    返回 dict：包含每点频域序列与汇总指标 summary。
    """
    pts = []
    for r in rows:
        if isinstance(r[1], complex):
            f, tc = float(r[0]), r[1]
        else:
            f = float(r[0])
            mag_db, ph = float(r[1]), float(r[2])
            # mag_db 若是线性的（绝对值<=1.5 时由调用方转换，这里约定传入已经是 dB）
            tc = (10.0 ** (mag_db / 20.0)) * cmath.exp(1j * math.radians(ph))
        if f <= 0:
            continue
        w = 2.0 * math.pi * f
        if derot_ts:
            tc = tc * cmath.exp(1j * w * derot_ts * ts_s)
        denom = 1.0 - tc
        if abs(denom) < 1e-12:
            lc = complex(1e12, 0.0)
        else:
            lc = tc / denom
        c = controller_c(f, kp, ki, ts_s)
        sc = 1.0 - tc
        cs_c = c * sc
        ps_c = tc / c if abs(c) > 1e-12 else complex(0.0, 0.0)
        pts.append((f, tc, lc, sc, cs_c, ps_c))
    pts.sort(key=lambda x: x[0])

    fs = [p[0] for p in pts]
    if len(pts) < 2:
        return {"ok": False, "reason": "频点数量不足（至少 2 个频点）"}

    def c_db(c):
        a = abs(c)
        return 20.0 * math.log10(a) if a > 1e-300 else -300.0

    l_db = [c_db(p[2]) for p in pts]
    t_db = [c_db(p[1]) for p in pts]
    l_ph_raw = [math.degrees(cmath.phase(p[2])) for p in pts]
    t_ph_raw = [math.degrees(cmath.phase(p[1])) for p in pts]
    l_ph = unwrap_deg(l_ph_raw)
    t_ph = unwrap_deg(t_ph_raw)
    # 把开环相位统一偏移到靠近 0° 起步分支（避免首点相位落在 -270 附近导致 PM 解释歧义）
    if l_ph and (l_ph[0] > 180.0 or l_ph[0] < -180.0):
        shift = -360.0 * round(l_ph[0] / 360.0)
        l_ph = [p + shift for p in l_ph]

    lxs = [math.log10(f) for f in fs]

    # ---- 0 dB 交越（可能多个，取最差 PM） ----
    cross_freqs = []
    cross_pms = []
    for x_c in _interp_x_at_y(lxs, l_db, 0.0):
        # 在 lx_c 处插值相位
        ph_c = l_ph[0]
        for i in range(len(lxs) - 1):
            if lxs[i] <= x_c <= lxs[i + 1] and lxs[i + 1] != lxs[i]:
                frac = (x_c - lxs[i]) / (lxs[i + 1] - lxs[i])
                ph_c = l_ph[i] + frac * (l_ph[i + 1] - l_ph[i])
                break
        fc = 10.0 ** x_c
        pm_c = 180.0 + ph_c
        cross_freqs.append(fc)
        cross_pms.append(pm_c)
    pm = min(cross_pms) if cross_pms else float("nan")
    pm_freq = cross_freqs[cross_pms.index(pm)] if cross_pms else float("nan")

    # ---- -180°（及其 ±360° 整数倍）相位交越 -> GM ----
    gm_list = []
    for i in range(len(lxs) - 1):
        p0, p1 = l_ph[i], l_ph[i + 1]
        m0 = math.floor((p0 + 180.0) / 360.0)
        m1 = math.floor((p1 + 180.0) / 360.0)
        if m0 == m1:
            continue
        m_lo, m_hi = (m0, m1) if m0 < m1 else (m1, m0)
        for m in range(m_lo, m_hi + 1):
            y_t = -180.0 - 360.0 * m
            if (p0 - y_t) * (p1 - y_t) <= 0 and p1 != p0:
                frac = (y_t - p0) / (p1 - p0)
                x_c = lxs[i] + frac * (lxs[i + 1] - lxs[i])
                db_c = l_db[i] + frac * (l_db[i + 1] - l_db[i])
                gm_list.append((10.0 ** x_c, -db_c))
    # 最差（最小 dB）增益裕度
    if gm_list:
        gm_freq, gm_db = min(gm_list, key=lambda item: item[1])
    else:
        gm_freq, gm_db = float("nan"), float("inf")

    # ---- 闭环 -3 dB 带宽（相对最低频增益下降 3.0103 dB） ----
    t_dc_db = t_db[0]
    target_db = t_dc_db - 3.0103
    bw_hz = float("nan")
    bw_cross_lx = _interp_x_at_y(lxs, t_db, target_db)
    if bw_cross_lx:
        bw_hz = 10.0 ** bw_cross_lx[0]

    # ---- 等效延时估计：在 0dB 交越前的相位-频率线性段做最小二乘斜率 ----
    fit_end = len(fs)
    if cross_freqs and cross_freqs[0] > fs[0]:
        # 取交越频率以下（且不超过第一个交越）的有效点
        f_lim = cross_freqs[0]
        fit_end = sum(1 for f in fs if f <= f_lim)
    fit_end = max(3, min(len(fs), fit_end))
    xs_fit = [2.0 * math.pi * f for f in fs[:fit_end]]
    ys_fit = [math.radians(p) for p in l_ph[:fit_end]]
    mean_x = sum(xs_fit) / len(xs_fit)
    mean_y = sum(ys_fit) / len(ys_fit)
    sxy = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs_fit, ys_fit))
    sxx = sum((x - mean_x) ** 2 for x in xs_fit)
    tau_s = -(sxy / sxx) if sxx > 0 else float("nan")
    tau_ts = tau_s / ts_s if ts_s > 0 else float("nan")

    s_db = [c_db(p[3]) for p in pts]
    cs_db = [c_db(p[4]) for p in pts]
    ps_db = [c_db(p[5]) for p in pts]
    ms = max(abs(p[3]) for p in pts)
    mt = max(abs(p[1]) for p in pts)

    return {
        "ok": True,
        "freqs": fs,
        "l_db": l_db, "l_ph": l_ph,
        "t_db": t_db, "t_ph": t_ph,
        "s_db": s_db, "cs_db": cs_db, "ps_db": ps_db,
        "l_c": [p[2] for p in pts],
        "t_c": [p[1] for p in pts],
        "c_db": [c_db(controller_c(f, kp, ki, ts_s)) for f in fs],
        "summary": {
            "pm_deg": pm, "pm_freq": pm_freq,
            "cross_freqs": cross_freqs, "cross_pms": cross_pms,
            "gm_db": gm_db, "gm_freq": gm_freq, "gm_list": gm_list,
            "bw_hz": bw_hz, "t_dc_db": t_dc_db,
            "ms": ms, "mt": mt,
            "tau_s": tau_s, "tau_ts": tau_ts,
        },
    }


# ----------------------------------------------------------------------------
# 频响 CSV 导入/导出（兼容 simulation/results/sweep_dft.csv 的列名）
# ----------------------------------------------------------------------------
def load_frf_csv(path):
    """读取频响 CSV，返回 [(freq_hz, mag_db, phase_deg_unwrapped), ...]。

    支持列名（自动忽略大小写与 BOM）：
      频率: f_Hz / freq / f / Hz / frequency
      幅值: dB / mag_db / T_dB（优先）；或 |T| / mag（线性幅值自动转 dB）
      相位: phase_deg / phase / deg / T_phase（单位：度）
      或复数列: t_real/t_imag 或 re/im
    """
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f)
        rows_raw = [r for r in reader if r and any(c.strip() for c in r)]
    if not rows_raw:
        raise ValueError("CSV 为空")

    def norm(s):
        return s.strip().lower().replace(" ", "").replace("|", "")

    header = [norm(c) for c in rows_raw[0]]
    has_header = not _is_float_str(rows_raw[0][0])
    col = {}
    if has_header:
        for i, h in enumerate(header):
            col[h] = i
        data_rows = rows_raw[1:]
    else:
        data_rows = rows_raw

    def pick(names):
        for n in names:
            if n in col:
                return col[n]
        return None

    idx_f = pick(["f_hz", "freq", "f", "hz", "frequency"])
    idx_db = pick(["db", "mag_db", "t_db", "magdb"])
    idx_mag = pick(["t", "mag", "abs_t", "magt"])
    idx_ph = pick(["phase_deg", "phase", "deg", "t_phase", "phasedeg"])
    idx_re = pick(["t_real", "real", "re"])
    idx_im = pick(["t_imag", "imag", "im"])

    out = []
    if not has_header:
        # 无表头默认前三列 freq, mag_db, phase_deg
        for r in data_rows:
            if len(r) >= 3:
                try:
                    out.append((float(r[0]), float(r[1]), float(r[2])))
                except ValueError:
                    pass
    else:
        if idx_f is None:
            raise ValueError("CSV 找不到频率列（支持 f_Hz / freq / f）")
        for r in data_rows:
            try:
                fv = float(r[idx_f])
            except (ValueError, IndexError):
                continue
            try:
                if idx_db is not None:
                    db = float(r[idx_db])
                elif idx_mag is not None:
                    m = abs(float(r[idx_mag]))
                    db = 20.0 * math.log10(m) if m > 0 else -300.0
                elif idx_re is not None and idx_im is not None:
                    re_v, im_v = float(r[idx_re]), float(r[idx_im])
                    c = complex(re_v, im_v)
                    db = 20.0 * math.log10(abs(c)) if abs(c) > 0 else -300.0
                    ph = math.degrees(cmath.phase(c))
                    out.append((fv, db, ph))
                    continue
                else:
                    raise ValueError("CSV 缺少幅值列（dB / |T| / t_real,t_imag）")
                if idx_ph is None:
                    raise ValueError("CSV 缺少相位列（phase_deg / phase）")
                ph = float(r[idx_ph])
            except (ValueError, IndexError):
                continue
            out.append((fv, db, ph))

    out.sort(key=lambda x: x[0])
    if len(out) < 2:
        raise ValueError("未解析到足够的有效频点（至少 2 个）")
    # 相位展开
    phu = unwrap_deg([o[2] for o in out])
    return [(o[0], o[1], p) for o, p in zip(out, phu)]


def _is_float_str(s):
    try:
        float(s)
        return True
    except (ValueError, TypeError):
        return False

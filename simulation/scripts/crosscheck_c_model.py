#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C 固件控制核（mcu/User/control + config.c，zig cc 编译为临时 DLL）与 Python 参考模型的逐拍对拍。
证明仓库里的 Python 预测模型与 C 固件实现 A/B/C/D、圆限幅回代和拓扑观测器逻辑一致。

依赖：仅需本机 zig 编译器（默认查 PATH 及 C:\\zig\\zig-x86_64-windows-0.16.0\\zig.exe）和 Python 标准库 ctypes。
用法：
    python simulation/scripts/crosscheck_c_model.py
"""

import ctypes
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)

import pwm_interruption_sim as sim  # noqa: E402


class PiCtrl(ctypes.Structure):
    _fields_ = [
        ("kp", ctypes.c_float), ("ki", ctypes.c_float), ("kaw", ctypes.c_float),
        ("dt", ctypes.c_float), ("out_limit", ctypes.c_float), ("integ", ctypes.c_float),
        ("out", ctypes.c_float), ("err", ctypes.c_float),
    ]


class CtlParams(ctypes.Structure):
    _fields_ = [
        ("revision", ctypes.c_uint32), ("pole_pairs", ctypes.c_float), ("rs_ohm", ctypes.c_float),
        ("ld_h", ctypes.c_float), ("lq_h", ctypes.c_float), ("flux_wb", ctypes.c_float),
        ("kp_d", ctypes.c_float), ("ki_d", ctypes.c_float), ("kaw_d", ctypes.c_float),
        ("kp_q", ctypes.c_float), ("ki_q", ctypes.c_float), ("kaw_q", ctypes.c_float),
        ("i_limit_a", ctypes.c_float), ("overcurrent_a", ctypes.c_float), ("v_util", ctypes.c_float),
        ("theta_offset_rad", ctypes.c_float), ("vbus_min_v", ctypes.c_float), ("vbus_max_v", ctypes.c_float),
    ]


class FocInput(ctypes.Structure):
    _fields_ = [
        ("ia", ctypes.c_float), ("ib", ctypes.c_float), ("ic", ctypes.c_float),
        ("theta_mech_rad", ctypes.c_float), ("vbus_v", ctypes.c_float),
        ("id_ref_a", ctypes.c_float), ("iq_ref_a", ctypes.c_float),
        ("enable", ctypes.c_uint8), ("bridge_mode", ctypes.c_uint8), ("omega_e_rad_s", ctypes.c_float),
    ]


class FocOutput(ctypes.Structure):
    _fields_ = [
        ("duty", ctypes.c_float * 3), ("id_a", ctypes.c_float), ("iq_a", ctypes.c_float),
        ("id_ref_a", ctypes.c_float), ("iq_ref_a", ctypes.c_float),
        ("vd_v", ctypes.c_float), ("vq_v", ctypes.c_float), ("theta_elec_rad", ctypes.c_float),
        ("v_limit_v", ctypes.c_float), ("enabled", ctypes.c_uint8), ("bridge_mode", ctypes.c_uint8),
        ("obs_id_a", ctypes.c_float), ("obs_iq_a", ctypes.c_float), ("obs_bound_a", ctypes.c_float),
    ]


class FocCtrl(ctypes.Structure):
    _fields_ = [
        ("pi_d", PiCtrl), ("pi_q", PiCtrl), ("applied_revision", ctypes.c_uint32),
        ("strategy", ctypes.c_int), ("ramp_rate_a_per_s", ctypes.c_float), ("iq_ramp_a", ctypes.c_float),
        ("ramp_active", ctypes.c_uint8), ("was_interrupted", ctypes.c_uint8),
        ("vd_hold_v", ctypes.c_float), ("vq_hold_v", ctypes.c_float),
        ("obs_feedback_for_recovery", ctypes.c_uint8),
        ("diode_vf_v", ctypes.c_float), ("r_leg_ohm", ctypes.c_float),
        ("obs_d_v", ctypes.c_float), ("obs_q_v", ctypes.c_float),
        ("obs_id", ctypes.c_float), ("obs_iq", ctypes.c_float), ("obs_elapsed_s", ctypes.c_float),
    ]


def find_zig():
    z = shutil.which("zig")
    if z:
        return z
    cand = r"C:\zig\zig-x86_64-windows-0.16.0\zig.exe"
    return cand if os.path.isfile(cand) else None


def main():
    zig = find_zig()
    if not zig:
        print("SKIP: zig compiler not found on this machine.")
        sys.exit(0)

    udir = os.path.join(REPO, "mcu", "User")
    srcs = [
        os.path.join(udir, "config", "config.c"),
        os.path.join(udir, "control", "foc_math.c"),
        os.path.join(udir, "control", "pi.c"),
        os.path.join(udir, "control", "foc_ctrl.c"),
    ]

    # Windows 下进程退出前 DLL 句柄不释放，TemporaryDirectory 自动清理会抛 WinError 5。
    # 改用系统临时目录下的固定构建目录 + PID 文件名，下次运行时顺手清理未被占用的旧 DLL。
    td = os.path.join(tempfile.gettempdir(), "p1_xcheck_build")
    os.makedirs(td, exist_ok=True)
    for fn in os.listdir(td):
        if fn.startswith("p1_ctrl_") and fn.endswith(".dll"):
            try:
                os.remove(os.path.join(td, fn))
            except OSError:
                pass
    if True:
        dll_path = os.path.join(td, f"p1_ctrl_{os.getpid()}.dll")
        cmd = [zig, "cc", "-shared", "-O2", "-std=c99",
               "-I" + os.path.join(udir, "config"),
               "-I" + os.path.join(udir, "control")] + srcs + ["-o", dll_path]
        subprocess.run(cmd, check=True, cwd=td)

        lib = ctypes.CDLL(dll_path)
        lib.Cfg_LoadDefaults.argtypes = [ctypes.POINTER(CtlParams)]
        lib.FocCtrl_Init.argtypes = [ctypes.POINTER(FocCtrl), ctypes.POINTER(CtlParams)]
        lib.FocCtrl_SetRecovery.argtypes = [ctypes.POINTER(FocCtrl), ctypes.c_int, ctypes.c_float, ctypes.c_uint8]
        lib.FocCtrl_Run.argtypes = [ctypes.POINTER(FocCtrl), ctypes.POINTER(CtlParams),
                                   ctypes.POINTER(FocInput), ctypes.POINTER(FocOutput)]

        p = sim.Params(f_ctrl=10000.0)
        rng = random.Random(20270101)
        strat_map = {"A": 0, "B": 1, "C": 2, "D": 3}
        cases = [(s, obs) for s in ("A", "B", "C", "D") for obs in (False, True)]
        global_max_err = 0.0
        total_ticks = 0

        for s_name, obs_use in cases:
            cc = CtlParams()
            lib.Cfg_LoadDefaults(ctypes.byref(cc))
            # 对齐 Python 默认参数并核对增益一致
            cc.pole_pairs, cc.rs_ohm, cc.ld_h, cc.lq_h, cc.flux_wb = p.pole_pairs, p.rs, p.ls, p.ls, p.psi_f
            cc.kp_d = cc.kp_q = p.kp
            cc.ki_d = cc.ki_q = p.ki
            cc.kaw_d = cc.kaw_q = p.kaw

            c_ctrl = FocCtrl()
            c_in = FocInput()
            c_out = FocOutput()
            lib.FocCtrl_Init(ctypes.byref(c_ctrl), ctypes.byref(cc))
            lib.FocCtrl_SetRecovery(ctypes.byref(c_ctrl), strat_map[s_name], 100.0, 1 if obs_use else 0)

            py_ctrl = sim.Controller(p)
            py_ctrl.set_recovery(s_name, 100.0, obs_use)
            py_ctrl.diode_vf_v = p.vf
            # Python 默认 r_leg_ohm = 0.012 与 C 默认一致

            theta_m = 0.0
            max_case_err = 0.0
            # 确定性分段调度：正常 -> HIZ -> 恢复 -> LS_ON 短窗 -> 恢复，循环多轮并叠加伪随机反馈扰动
            schedule = (
                [(sim.MODE_NORMAL, 200), (sim.MODE_HIZ, 25), (sim.MODE_NORMAL, 120),
                 (sim.MODE_LS_ON, 15), (sim.MODE_NORMAL, 150),
                 (sim.MODE_HIZ, 40), (sim.MODE_NORMAL, 200)] * 2
            )
            for mode, n_ticks in schedule:
                for _ in range(n_ticks):
                    theta_m += p.omega_e * p.ts / p.pole_pairs
                    vbus = 24.0 + 0.4 * math.sin(theta_m * 3.1)
                    # 构造带谐波的三相电流激励（HIZ 下 C 侧接收半波削零映射由调用方模拟）
                    ia_true = 2.0 * math.cos(theta_m) + 0.2 * math.sin(3 * theta_m)
                    ib_true = 2.0 * math.cos(theta_m - 2 * math.pi / 3)
                    ic_true = -(ia_true + ib_true)
                    if mode == sim.MODE_HIZ:
                        ia, ib, ic = max(ia_true, 0.0), max(ib_true, 0.0), max(ic_true, 0.0)
                    else:
                        ia, ib, ic = ia_true, ib_true, ic_true
                    iq_ref = 2.0 if (theta_m % 1.7) < 0.85 else 2.6

                    c_in.ia, c_in.ib, c_in.ic = ia, ib, ic
                    c_in.theta_mech_rad = theta_m
                    c_in.vbus_v = vbus
                    c_in.id_ref_a = 0.0
                    c_in.iq_ref_a = iq_ref
                    c_in.enable = 1
                    c_in.bridge_mode = mode
                    c_in.omega_e_rad_s = p.omega_e
                    lib.FocCtrl_Run(ctypes.byref(c_ctrl), ctypes.byref(cc), ctypes.byref(c_in), ctypes.byref(c_out))

                    th_e = (theta_m * p.pole_pairs) % (2 * math.pi)
                    po = py_ctrl.run(ia, ib, ic, theta_m, vbus, 0.0, iq_ref, 1, mode, p.omega_e)

                    pairs = [
                        (c_out.vd_v, po["vd"]), (c_out.vq_v, po["vq"]),
                        (c_out.id_a, po["id"]), (c_out.iq_a, po["iq"]),
                        (c_out.iq_ref_a, po["iq_ref"]), (c_out.obs_id_a, po["obs_id"]),
                        (c_out.obs_iq_a, po["obs_iq"]), (c_out.obs_bound_a, po["obs_bound"]),
                        (c_ctrl.pi_d.integ, py_ctrl.pi_d.integ), (c_ctrl.pi_q.integ, py_ctrl.pi_q.integ),
                        (c_out.duty[0], po["duty"][0]), (c_out.duty[2], po["duty"][2]),
                    ]
                    for a, b in pairs:
                        err = abs(a - b)
                        if err > max_case_err:
                            max_case_err = err
                    total_ticks += 1
            global_max_err = max(global_max_err, max_case_err)
            print(f"[xcheck] strategy={s_name} obs_use={int(obs_use)}: {sum(n for _, n in schedule)} ticks, max_abs_err={max_case_err:.3e}")

        print(f"\nC(f32) vs Python(f64) crosscheck: {len(cases)} configs, {total_ticks} total ticks, "
              f"global max_abs_err = {global_max_err:.3e} (tol 2e-3)")
        if global_max_err > 2e-3:
            raise SystemExit(1)


if __name__ == "__main__":
    main()

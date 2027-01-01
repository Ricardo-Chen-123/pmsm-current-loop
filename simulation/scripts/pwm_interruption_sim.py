#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
P1 参考模型：PWM 中断期间三低边电流测量有效性与 FOC 恢复策略对照（纯 Python 标准库，零第三方依赖）。

模型边界（解读结果前必读）：
1. 正常 SVPWM 期桥端电压取 PWM 周期平均值（ZOH），并假设正常同步采样点落在低边有效窗口内；
   窄脉冲/死区引起的正常态窗口失效另用 T_valid 窗口判据分析，不在本平均模型里模拟高频载波。
2. 中断态 HIZ（COAST 或 OISx=OISxN=0 的 BKIN）按相电流极性切换体二极管路径：
   - i_x > 0：PGND -> R_sh -> 低边体二极管 -> 相绕组，分流电阻测到 i_x（i_hat = i_x）；
   - i_x < 0：绕组 -> 上桥体二极管 -> V_DC 母线（绕开本相分流电阻），i_hat ≈ 0，并向母线泵回能量；
   -> 稳态导通映射 i_hat_x ≈ max(i_x, 0)（正半波保留、负半周削零，禁止 i_c=-(ia+ib) 重构）。
   为消除 i_x=0 处数值抖振，在 ±I_EPS 内对二极管节点电压做线性过渡（平滑换流带）。
3. 中断态 LS_ON（OISxN=1 三低边沟道导通）：v_x = -R_leg*i_x，R_leg = R_DS(on)+R_sh（正阻尼）；
   物理上属 ASC 制动，本模型只做低速低能机理对照，台架须遵守安全红线。
4. 短中断窗口内 omega_e 按恒定近似（未耦合机械惯量 J；真实台架须用编码器实测 θ(t) 核算 gamma）。
   观测器输入电压按中断桥拓扑计算，不把最后一次命令 v_dq* 冒充桥端电压。

运行：
    python simulation/scripts/pwm_interruption_sim.py
    python simulation/scripts/pwm_interruption_sim.py --f-ctrl 20000
输出：simulation/results/*.csv、model_checks.json 与 simulation/figs/*.svg。
"""

import argparse
import csv
import html
import json
import math
import os

PI = math.pi
TWO_PI = 2.0 * math.pi
INV_SQRT3 = 1.0 / math.sqrt(3.0)
HALF_SQRT3 = math.sqrt(3.0) / 2.0

# 学生 t 双侧 95% 临界值（df=1..30 常用值表，避免第三方统计库依赖）
T_CRIT_95 = {
    1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306,
    9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131, 16: 2.120,
    17: 2.110, 18: 2.101, 19: 2.093, 20: 2.086, 21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064,
    25: 2.060, 26: 2.056, 27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042,
}

MODE_NORMAL = 0
MODE_HIZ = 1
MODE_LS_ON = 2

STRAT_A = "A"  # 不冻结
STRAT_B = "B"  # 冻结积分器
STRAT_C = "C"  # 冻结 + 恢复后参考斜坡
STRAT_D = "D"  # 解析积分器预置（含圆限幅投影）


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def clarke(a, b, c):
    return ((2.0 * a - b - c) / 3.0, (b - c) * INV_SQRT3)


def park(al, be, th):
    s, c = math.sin(th), math.cos(th)
    return (al * c + be * s, -al * s + be * c)


def inv_park(d, q, th):
    s, c = math.sin(th), math.cos(th)
    return (d * c - q * s, d * s + q * c)


def inv_clarke(al, be):
    return (al, -0.5 * al + HALF_SQRT3 * be, -0.5 * al - HALF_SQRT3 * be)


def limit_circle(vd, vq, v_max):
    if v_max <= 0.0:
        return 0.0, 0.0
    mag2 = vd * vd + vq * vq
    if mag2 <= v_max * v_max:
        return vd, vq
    scale = v_max / math.sqrt(mag2)
    return vd * scale, vq * scale


def observer_error_bound(e0, D, rs, L, t):
    if rs <= 0.0 or L <= 0.0 or t < 0.0:
        return 0.0
    if t == 0.0:
        return abs(e0)
    decay = math.exp(-(rs / L) * t)
    return abs(e0) * decay + (abs(D) / rs) * (1.0 - decay)


class Params:
    """与 mcu/User 默认配置对齐的预研假设参数（正式实验前必须用实测值替换）。"""

    def __init__(self, f_ctrl=10000.0, v_dc=24.0):
        self.v_dc = v_dc
        self.rs = 0.25                 # 相电阻 Ohm（假设）
        self.ls = 0.00020              # Ld=Lq=0.20 mH（表贴式假设）
        self.psi_f = 0.015             # 永磁磁链 Wb（假设）
        self.pole_pairs = 4.0          # 4 对极
        self.rpm = 500.0               # 机械转速 rpm（假设运行点）
        self.v_util = 0.95
        self.vbus_max_v = 30.0         # 对应 config.c 默认 vbus_max_v
        self.i_limit_a = 10.0          # 对应默认 i_limit
        self.f_ctrl = f_ctrl
        self.ts = 1.0 / f_ctrl
        self.bw_hz = 800.0
        wc = TWO_PI * self.bw_hz
        self.kp = self.ls * wc          # 与 config.c 带宽法默认一致
        self.ki = self.rs * wc
        self.kaw = self.ki / self.kp
        self.out_limit = self.vbus_max_v * self.v_util * INV_SQRT3
        self.omega_e = (self.rpm / 60.0) * TWO_PI * self.pole_pairs
        self.vf = 0.8                  # 体二极管正向压降 V
        self.r_sh = 0.007              # 原板约 7 mΩ 采样电阻
        self.r_leg = 0.012             # R_DS(on)+R_sh 假设合计 12 mΩ
        self.i_eps = 0.02              # 二极管平滑换流半带宽 A（仅数值平滑）
        self.obs_d_d = 2.0             # 观测器集总误差幅值界 D_d / D_q（V，与 C 默认一致）
        self.obs_d_q = 2.0

    def v_max(self):
        return self.v_util * self.v_dc * INV_SQRT3

    def diag_state(self):
        return {
            "V_dc_V": self.v_dc, "Rs_Ohm": self.rs, "Ls_H": self.ls,
            "psi_f_Wb": self.psi_f, "pole_pairs": self.pole_pairs,
            "rpm": self.rpm, "omega_e_rad_s": round(self.omega_e, 4),
            "f_ctrl_Hz": self.f_ctrl, "Ts_us": self.ts * 1e6,
            "kp": round(self.kp, 5), "ki": round(self.ki, 3),
            "v_limit_V": round(self.v_max(), 4), "vf_V": self.vf, "r_leg_Ohm": self.r_leg,
        }


class PiModel:
    def __init__(self, p):
        self.kp, self.ki, self.kaw, self.dt, self.out_limit = p.kp, p.ki, p.kaw, p.ts, p.out_limit
        self.integ = 0.0
        self.out = 0.0
        self.err = 0.0

    def calc_unsat(self, ref, fb):
        self.err = ref - fb
        return self.kp * self.err + self.integ

    def apply_update(self, u_unsat, u_applied):
        self.integ += self.dt * (self.ki * self.err + self.kaw * (u_applied - u_unsat))
        self.integ = clamp(self.integ, -self.out_limit, self.out_limit)
        self.out = clamp(u_applied, -self.out_limit, self.out_limit)

    def hold_output(self, u_out):
        self.out = clamp(u_out, -self.out_limit, self.out_limit)

    def preset_for_target(self, v_target, ref, fb):
        e = ref - fb
        integ_pre = v_target - self.kp * e
        self.err = e
        self.integ = clamp(integ_pre, -self.out_limit, self.out_limit)
        self.out = clamp(self.kp * self.err + self.integ, -self.out_limit, self.out_limit)


class Controller:
    """与 mcu/User/control/foc_ctrl.c 逐行对应的 Python 参考实现（float64）。"""

    def __init__(self, p):
        self.p = p
        self.pi_d = PiModel(p)
        self.pi_q = PiModel(p)
        self.strategy = STRAT_A
        self.ramp_rate = 100.0
        self.iq_ramp = 0.0
        self.ramp_active = False
        self.was_interrupted = False
        self.vd_hold = 0.0
        self.vq_hold = 0.0
        self.obs_use_for_recovery = False
        self.obs_id = 0.0
        self.obs_iq = 0.0
        self.obs_elapsed = 0.0

    def set_recovery(self, strategy, ramp_rate_a_per_s=10.0, obs_use=False):
        self.strategy = strategy
        self.ramp_rate = ramp_rate_a_per_s if ramp_rate_a_per_s > 0 else 100.0
        self.obs_use_for_recovery = obs_use
        if strategy != STRAT_C:
            self.ramp_active = False

    def _obs_step(self, mode, theta, vbus, omega_e):
        p = self.p
        n_sub = 10
        dt_sub = p.ts / n_sub
        for k in range(n_sub):
            th_s = theta + omega_e * dt_sub * (k + 0.5)
            s_th, c_th = math.sin(th_s), math.cos(th_s)
            al_i = self.obs_id * c_th - self.obs_iq * s_th
            be_i = self.obs_id * s_th + self.obs_iq * c_th
            ia, ib, ic = inv_clarke(al_i, be_i)
            if mode == MODE_HIZ:
                vf = p.vf
                va = -vf if ia > 0.0 else (vbus + vf)
                vb = -vf if ib > 0.0 else (vbus + vf)
                vc = -vf if ic > 0.0 else (vbus + vf)
            else:
                va, vb, vc = -p.r_leg * ia, -p.r_leg * ib, -p.r_leg * ic
            al_v = (2.0 * va - vb - vc) * (1.0 / 3.0)
            be_v = (vb - vc) * INV_SQRT3
            vd_b = al_v * c_th + be_v * s_th
            vq_b = -al_v * s_th + be_v * c_th
            id_old, iq_old = self.obs_id, self.obs_iq
            self.obs_id = id_old + (dt_sub / p.ls) * (vd_b - p.rs * id_old + omega_e * p.ls * iq_old)
            self.obs_iq = iq_old + (dt_sub / p.ls) * (vq_b - p.rs * iq_old - omega_e * (p.ls * id_old + p.psi_f))
        self.obs_elapsed += p.ts

    def run(self, ia, ib, ic, theta_mech, vbus, id_ref_in, iq_ref_in, enable, bridge_mode, omega_e):
        p = self.p
        th = (theta_mech * p.pole_pairs) % TWO_PI
        al, be = clarke(ia, ib, ic)
        i_d, i_q = park(al, be, th)
        id_ref = clamp(id_ref_in, -p.i_limit_a, p.i_limit_a)
        iq_target = clamp(iq_ref_in, -p.i_limit_a, p.i_limit_a)
        mode = bridge_mode if bridge_mode in (MODE_HIZ, MODE_LS_ON) else MODE_NORMAL
        interrupted = mode != MODE_NORMAL
        recovering_now = self.was_interrupted and not interrupted

        if not enable:
            self.pi_d.integ = self.pi_d.out = 0.0
            self.pi_q.integ = self.pi_q.out = 0.0
            self.iq_ramp = 0.0
            self.ramp_active = False
            self.was_interrupted = False
            self.vd_hold = self.vq_hold = 0.0
            self.obs_id = self.obs_iq = self.obs_elapsed = 0.0
            return dict(duty=(0.5, 0.5, 0.5), vd=0.0, vq=0.0, id=i_d, iq=i_q, iq_ref=0.0,
                        v_limit=0.0, obs_id=0.0, obs_iq=0.0, obs_bound=0.0)

        v_max = p.v_util * vbus * INV_SQRT3 if vbus > 0.0 else 0.0

        iq_ref = iq_target
        if self.strategy == STRAT_C:
            if recovering_now:
                self.iq_ramp = clamp(i_q, -p.i_limit_a, p.i_limit_a)
                self.ramp_active = True
            if self.ramp_active and not interrupted:
                step = self.ramp_rate * p.ts
                if self.iq_ramp < iq_target - step:
                    self.iq_ramp += step
                elif self.iq_ramp > iq_target + step:
                    self.iq_ramp -= step
                else:
                    self.iq_ramp = iq_target
                    self.ramp_active = False
                iq_ref = self.iq_ramp
            elif self.ramp_active:
                iq_ref = self.iq_ramp
        else:
            self.ramp_active = False

        fb_d, fb_q = i_d, i_q
        if self.strategy == STRAT_D and recovering_now:
            vd_t, vq_t = limit_circle(self.vd_hold, self.vq_hold, v_max)
            if self.obs_use_for_recovery:
                fb_d, fb_q = self.obs_id, self.obs_iq
            self.pi_d.preset_for_target(vd_t, id_ref, fb_d)
            self.pi_q.preset_for_target(vq_t, iq_ref, fb_q)

        vd_u = self.pi_d.calc_unsat(id_ref, fb_d)
        vq_u = self.pi_q.calc_unsat(iq_ref, fb_q)
        vd, vq = limit_circle(vd_u, vq_u, v_max)

        if interrupted and self.strategy != STRAT_A:
            self.pi_d.hold_output(vd)
            self.pi_q.hold_output(vq)
        else:
            self.pi_d.apply_update(vd_u, vd)
            self.pi_q.apply_update(vq_u, vq)
            if not interrupted:
                self.vd_hold, self.vq_hold = vd, vq

        if not interrupted:
            self.obs_id, self.obs_iq = i_d, i_q
            self.obs_elapsed = 0.0
            obs_bound = 0.0
        else:
            self._obs_step(mode, th, vbus, omega_e)
            bd = observer_error_bound(0.0, p.obs_d_d, p.rs, p.ls, self.obs_elapsed)
            bq = observer_error_bound(0.0, p.obs_d_q, p.rs, p.ls, self.obs_elapsed)
            obs_bound = max(bd, bq)

        self.was_interrupted = interrupted
        val, vbe = inv_park(vd, vq, th)
        va, vb, vc = inv_clarke(val, vbe)
        if vbus <= 0.0:
            duty = (0.5, 0.5, 0.5)
        else:
            vmax, vmin = max(va, vb, vc), min(va, vb, vc)
            voff = -0.5 * (vmax + vmin)
            duty = tuple(clamp((v + voff) / vbus + 0.5, 0.0, 1.0) for v in (va, vb, vc))

        return dict(duty=duty, vd=vd, vq=vq, id=i_d, iq=i_q, iq_ref=iq_ref,
                    v_limit=v_max, obs_id=self.obs_id, obs_iq=self.obs_iq, obs_bound=obs_bound)


class Plant:
    """星形三相 SPMSM 相域模型（i_x 以桥臂中点 x -> 绕组为正，三相之和恒为 0）。"""

    def __init__(self, p):
        self.p = p
        self.ia = 0.0
        self.ib = 0.0
        self.ic = 0.0
        self.pumpback_coulomb = 0.0

    def step(self, duration_s, ctrl, mode, theta_e0):
        p = self.p
        n_sub = max(2, int(round(duration_s / 10e-6)))
        dt = duration_s / n_sub
        duty = ctrl["duty"]
        pumpback = 0.0

        for k in range(n_sub):
            t_local = (k + 0.5) * dt
            th = theta_e0 + p.omega_e * t_local
            ea, eb, ec = inv_clarke(-p.omega_e * p.psi_f * math.sin(th), p.omega_e * p.psi_f * math.cos(th))
            ia, ib, ic = self.ia, self.ib, self.ic

            if mode == MODE_NORMAL:
                va, vb, vc = duty[0] * p.v_dc, duty[1] * p.v_dc, duty[2] * p.v_dc
            elif mode == MODE_LS_ON:
                va, vb, vc = -p.r_leg * ia, -p.r_leg * ib, -p.r_leg * ic
            else:
                v_bus_ret = p.v_dc + p.vf
                v_ph = []
                for i_x in (ia, ib, ic):
                    if i_x > p.i_eps:
                        vx = -p.vf - p.r_sh * i_x
                    elif i_x < -p.i_eps:
                        vx = v_bus_ret
                    else:
                        w = (i_x + p.i_eps) / (2.0 * p.i_eps)
                        vx = w * (-p.vf - p.r_sh * i_x) + (1.0 - w) * v_bus_ret
                    v_ph.append(vx)
                va, vb, vc = v_ph
                pumpback += max(-ia, 0.0) + max(-ib, 0.0) + max(-ic, 0.0)

            vn = (va + vb + vc) / 3.0
            self.ia += ((va - vn) - p.rs * ia - ea) / p.ls * dt
            self.ib += ((vb - vn) - p.rs * ib - eb) / p.ls * dt
            self.ic += ((vc - vn) - p.rs * ic - ec) / p.ls * dt

        self.pumpback_coulomb += pumpback * dt


def adc_feedback(plant, mode):
    if mode == MODE_HIZ:
        return (max(plant.ia, 0.0), max(plant.ib, 0.0), max(plant.ic, 0.0))
    return (plant.ia, plant.ib, plant.ic)


def compute_metrics(rec, p, id_ref_a, iq_ref_a):
    i_ref_mag = math.hypot(id_ref_a, iq_ref_a)
    post = [r for r in rec if r["phase"] in ("rec0", "post")]
    band = max(0.05 * abs(iq_ref_a), 0.1)

    i_peak_true = max(math.hypot(r["id_true"], r["iq_true"]) for r in post)
    i_peak_adc = max(math.hypot(r["id_adc"], r["iq_adc"]) for r in post)
    v_cmd_peak = max(math.hypot(r["vd"], r["vq"]) for r in post)

    t_rec0 = post[0]["t"]
    t_set_ms = float("nan")
    for idx in range(len(post)):
        if all(abs(post[j]["iq_true"] - iq_ref_a) <= band for j in range(idx, len(post))):
            t_set_ms = (post[idx]["t"] - t_rec0) * 1e3
            break

    vd_pre, vq_pre = post[0]["vd_hold_pre"], post[0]["vq_hold_pre"]
    dv_jump = math.hypot(post[0]["vd"] - vd_pre, post[0]["vq"] - vq_pre)

    off = [r for r in rec if r["phase"] == "off"]
    i_end_off = math.hypot(off[-1]["id_true"], off[-1]["iq_true"])
    window_ms = (post[-1]["t"] - t_rec0) * 1e3 + p.ts * 1e3
    iq_bias_off = sum(r["iq_adc"] - r["iq_true"] for r in off) / len(off)
    iq_rms_adc_off = math.sqrt(sum((r["iq_adc"] - r["iq_true"]) ** 2 for r in off) / len(off))
    iq_rms_obs_off = math.sqrt(sum((r["obs_iq"] - r["iq_true"]) ** 2 for r in off) / len(off))

    return dict(
        iq_bias_off_A=iq_bias_off, iq_rms_err_adc_off_A=iq_rms_adc_off, iq_rms_err_obs_off_A=iq_rms_obs_off,
        i_end_off_A=i_end_off,
        i_peak_true_A=i_peak_true, i_peak_adc_A=i_peak_adc,
        dI_over_true_A=i_peak_true - i_ref_mag, dI_over_adc_A=i_peak_adc - i_ref_mag,
        dI_over_above_boundary_A=i_peak_true - max(i_ref_mag, i_end_off),
        v_cmd_peak_V=v_cmd_peak, t_settling_ms=t_set_ms, dv_jump_v=dv_jump,
        iq_pre_ss_err_A=post[0]["iq_pre_err"],
    )


def run_trial(p, strategy, mode_off=MODE_HIZ, t_off_s=0.002, theta_inj_rad=0.0,
              iq_ref_a=2.0, id_ref_a=0.0, ramp_rate=100.0, obs_use=False, warm_s=0.06, post_s=0.050):
    ctrl = Controller(p)
    ctrl.set_recovery(strategy, ramp_rate, obs_use)
    plant = Plant(p)
    theta_e0 = theta_inj_rad - p.omega_e * warm_s
    n_warm = int(round(warm_s / p.ts))
    n_off = int(round(t_off_s / p.ts))
    n_post = int(round(post_s / p.ts))

    rec = []
    t = 0.0
    warm_tail_start = warm_s - 0.002

    for k in range(n_warm):
        th_e = theta_e0 + p.omega_e * t
        fb_a, fb_b, fb_c = adc_feedback(plant, MODE_NORMAL)
        ctrl_out = ctrl.run(fb_a, fb_b, fb_c, th_e / p.pole_pairs, p.v_dc, id_ref_a, iq_ref_a, 1, MODE_NORMAL, p.omega_e)
        if t >= warm_tail_start:
            al_t, be_t = clarke(plant.ia, plant.ib, plant.ic)
            id_t, iq_t = park(al_t, be_t, th_e)
            rec.append(dict(t=t, phase="pre", bridge=MODE_NORMAL, ia=plant.ia, ib=plant.ib, ic=plant.ic,
                            id_true=id_t, iq_true=iq_t, vd=ctrl_out["vd"], vq=ctrl_out["vq"],
                            id_adc=ctrl_out["id"], iq_adc=ctrl_out["iq"], iq_ref=ctrl_out["iq_ref"],
                            obs_id=ctrl_out["obs_id"], obs_iq=ctrl_out["obs_iq"],
                            obs_bound=ctrl_out["obs_bound"], integ_q=ctrl.pi_q.integ,
                            vd_hold_pre=ctrl_out["vd"], vq_hold_pre=ctrl_out["vq"], iq_pre_err=0.0))
        plant.step(p.ts, ctrl_out, MODE_NORMAL, th_e)
        t += p.ts

    iq_pre_err = abs(rec[-1]["iq_true"] - iq_ref_a)
    integ_q_before_off = ctrl.pi_q.integ

    for k in range(n_off):
        th_e = theta_e0 + p.omega_e * t
        fb_a, fb_b, fb_c = adc_feedback(plant, mode_off)
        ctrl_out = ctrl.run(fb_a, fb_b, fb_c, th_e / p.pole_pairs, p.v_dc, id_ref_a, iq_ref_a, 1, mode_off, p.omega_e)
        al_t, be_t = clarke(plant.ia, plant.ib, plant.ic)
        id_t, iq_t = park(al_t, be_t, th_e)
        rec.append(dict(t=t, phase="off", bridge=mode_off, ia=plant.ia, ib=plant.ib, ic=plant.ic,
                        id_true=id_t, iq_true=iq_t, vd=ctrl_out["vd"], vq=ctrl_out["vq"],
                        id_adc=ctrl_out["id"], iq_adc=ctrl_out["iq"], iq_ref=ctrl_out["iq_ref"],
                        obs_id=ctrl_out["obs_id"], obs_iq=ctrl_out["obs_iq"],
                        obs_bound=ctrl_out["obs_bound"], integ_q=ctrl.pi_q.integ,
                        vd_hold_pre=ctrl.vd_hold, vq_hold_pre=ctrl.vq_hold, iq_pre_err=iq_pre_err))
        plant.step(p.ts, ctrl_out, mode_off, th_e)
        t += p.ts

    integ_q_end_off = ctrl.pi_q.integ
    vd_hold_pre, vq_hold_pre = ctrl.vd_hold, ctrl.vq_hold

    for k in range(n_post):
        th_e = theta_e0 + p.omega_e * t
        fb_a, fb_b, fb_c = adc_feedback(plant, MODE_NORMAL)
        ctrl_out = ctrl.run(fb_a, fb_b, fb_c, th_e / p.pole_pairs, p.v_dc, id_ref_a, iq_ref_a, 1, MODE_NORMAL, p.omega_e)
        al_t, be_t = clarke(plant.ia, plant.ib, plant.ic)
        id_t, iq_t = park(al_t, be_t, th_e)
        rec.append(dict(t=t, phase="rec0" if k == 0 else "post", bridge=MODE_NORMAL,
                        ia=plant.ia, ib=plant.ib, ic=plant.ic, id_true=id_t, iq_true=iq_t,
                        vd=ctrl_out["vd"], vq=ctrl_out["vq"], id_adc=ctrl_out["id"], iq_adc=ctrl_out["iq"],
                        iq_ref=ctrl_out["iq_ref"], obs_id=ctrl_out["obs_id"], obs_iq=ctrl_out["obs_iq"],
                        obs_bound=ctrl_out["obs_bound"], integ_q=ctrl.pi_q.integ,
                        vd_hold_pre=vd_hold_pre, vq_hold_pre=vq_hold_pre, iq_pre_err=iq_pre_err))
        plant.step(p.ts, ctrl_out, MODE_NORMAL, th_e)
        t += p.ts

    metrics = compute_metrics(rec, p, id_ref_a, iq_ref_a)
    metrics["integ_drift_during_off_A"] = abs(integ_q_end_off - integ_q_before_off)
    metrics["pumpback_charge_mC"] = plant.pumpback_coulomb * 1e3
    return metrics, rec


def summarize(vals):
    n = len(vals)
    mean = sum(vals) / n
    var = sum((v - mean) ** 2 for v in vals) / (n - 1) if n > 1 else 0.0
    sd = math.sqrt(var)
    tcrit = T_CRIT_95.get(n - 1, 1.96)
    ci = tcrit * sd / math.sqrt(n) if n > 1 else 0.0
    return mean, sd, ci, min(vals), max(vals)


# ---------------- 纯标准库 SVG 折线/误差棒绘图 ----------------

PALETTE = {
    "A": "#d62728", "B": "#1f77b4", "C": "#9467bd", "D": "#2ca02c", "D_obs": "#ff7f0e",
}


def nice_ticks(vmin, vmax, target_count=5):
    if vmax <= vmin:
        return [vmin, vmin + 1.0]
    raw_step = (vmax - vmin) / max(1, target_count)
    mag = 10.0 ** math.floor(math.log10(raw_step))
    norm = raw_step / mag
    if norm <= 1.0:
        mult = 1.0
    elif norm <= 2.0:
        mult = 2.0
    elif norm <= 2.5:
        mult = 2.5
    elif norm <= 5.0:
        mult = 5.0
    else:
        mult = 10.0
    step = mult * mag
    t0 = math.ceil(vmin / step - 1e-9) * step
    out = []
    v = t0
    while v <= vmax + 1e-9:
        out.append(round(v, 10))
        v += step
    return out


def write_svg_lines(path, title, xlabel, ylabel, series, ymax_zero=False, vlines=None):
    """series: list of (label, color, [(x, y)], optional_ci_list_or_None); vlines: [(x, label)]."""
    W, H = 920, 520
    ml, mr, mt, mb = 80, 230, 55, 65
    pw, ph = W - ml - mr, H - mt - mb
    xs = [pt[0] for s in series for pt in s[2]]
    ys = []
    for s in series:
        ci = s[3] if len(s) > 3 else None
        for i, (x, y) in enumerate(s[2]):
            lo = y - (ci[i] if ci else 0.0)
            hi = y + (ci[i] if ci else 0.0)
            ys.extend([lo, hi])
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    if ymax_zero:
        ymax = max(ymax, 0.0)
    if xmax <= xmin:
        xmax = xmin + 1.0
    if ymax - ymin < 1e-6:
        ymax = ymin + 1.0
    pad_y = 0.08 * (ymax - ymin)
    ymin -= pad_y
    ymax += pad_y

    def sx(x):
        return ml + (x - xmin) / (xmax - xmin) * pw

    def sy(y):
        return mt + (ymax - y) / (ymax - ymin) * ph

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
           '<rect width="100%" height="100%" fill="white"/>',
           f'<text x="{W/2:.0f}" y="28" text-anchor="middle" font-family="Segoe UI,Arial,sans-serif" font-size="17" font-weight="bold" fill="#222">{html.escape(title)}</text>']

    for yv in nice_ticks(ymin, ymax, 5):
        yy = sy(yv)
        out.append(f'<line x1="{ml}" y1="{yy:.1f}" x2="{ml+pw}" y2="{yy:.1f}" stroke="#e3e3e3" stroke-width="1"/>')
        out.append(f'<text x="{ml-8}" y="{yy+4:.1f}" text-anchor="end" font-family="Consolas,monospace" font-size="12" fill="#444">{yv:.4g}</text>')
    for xv in nice_ticks(xmin, xmax, 6):
        xx = sx(xv)
        out.append(f'<line x1="{xx:.1f}" y1="{mt}" x2="{xx:.1f}" y2="{mt+ph}" stroke="#eeeeee" stroke-width="1"/>')
        out.append(f'<text x="{xx:.1f}" y="{mt+ph+20}" text-anchor="middle" font-family="Consolas,monospace" font-size="12" fill="#444">{xv:.4g}</text>')
    for xv, vlabel in (vlines or []):
        if xmin <= xv <= xmax:
            xx = sx(xv)
            out.append(f'<line x1="{xx:.1f}" y1="{mt}" x2="{xx:.1f}" y2="{mt+ph}" stroke="#b91c1c" stroke-width="1.4" stroke-dasharray="5 4"/>')
            out.append(f'<text x="{xx+4:.1f}" y="{mt-7}" text-anchor="start" font-family="Segoe UI,Arial,sans-serif" font-size="11.5" fill="#b91c1c">{html.escape(vlabel)}</text>')

    out.append(f'<rect x="{ml}" y="{mt}" width="{pw}" height="{ph}" fill="none" stroke="#333" stroke-width="1.2"/>')
    out.append(f'<text x="{ml+pw/2:.0f}" y="{H-14}" text-anchor="middle" font-family="Segoe UI,Arial,sans-serif" font-size="13" fill="#333">{html.escape(xlabel)}</text>')
    out.append(f'<text x="20" y="{mt+ph/2:.0f}" transform="rotate(-90 20 {mt+ph/2:.0f})" text-anchor="middle" font-family="Segoe UI,Arial,sans-serif" font-size="13" fill="#333">{html.escape(ylabel)}</text>')

    for idx, s in enumerate(series):
        label, color, pts = s[0], s[1], s[2]
        ci = s[3] if len(s) > 3 else None
        if ci:
            for i, (x, y) in enumerate(pts):
                xx = sx(x)
                out.append(f'<line x1="{xx:.1f}" y1="{sy(y-ci[i]):.1f}" x2="{xx:.1f}" y2="{sy(y+ci[i]):.1f}" stroke="{color}" stroke-width="1" opacity="0.45"/>')
        coords = " ".join(f"{sx(x):.1f},{sy(y):.1f}" for x, y in pts)
        out.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="2.2"/>')
        ly = mt + 20 + idx * 24
        out.append(f'<line x1="{ml+pw+16}" y1="{ly}" x2="{ml+pw+40}" y2="{ly}" stroke="{color}" stroke-width="3"/>')
        out.append(f'<text x="{ml+pw+46}" y="{ly+4}" font-family="Segoe UI,Arial,sans-serif" font-size="12" fill="#222">{html.escape(label)}</text>')

    out.append('</svg>')
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write("\n".join(out) + "\n")


def write_csv(path, fieldnames, rows):
    with open(path, 'w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in rows:
            w.writerow(r)


def run_main_matrix(p):
    n_phase = 16
    phases = [TWO_PI * m / n_phase for m in range(n_phase)]
    t_off = 0.002
    cells = []
    raw_rows = []
    series_hiz = []

    combos = [(MODE_HIZ, STRAT_A), (MODE_HIZ, STRAT_B), (MODE_HIZ, STRAT_C), (MODE_HIZ, STRAT_D),
              (MODE_LS_ON, STRAT_A), (MODE_LS_ON, STRAT_B), (MODE_LS_ON, STRAT_C), (MODE_LS_ON, STRAT_D),
              (MODE_HIZ, "D_obs")]

    for mode_off, tag in combos:
        strat = STRAT_D if tag == "D_obs" else tag
        obs_use = (tag == "D_obs")
        trials = []
        for th in phases:
            m, _ = run_trial(p, strat, mode_off=mode_off, t_off_s=t_off, theta_inj_rad=th,
                             ramp_rate=100.0, obs_use=obs_use)
            trials.append(m)
            raw_rows.append(dict(
                bridge_mode="HIZ" if mode_off == MODE_HIZ else "LS_ON", strategy=tag,
                theta_inj_deg=round(math.degrees(th), 3), T_off_ms=round(t_off * 1e3, 4),
                **{k: (round(v, 6) if isinstance(v, float) and v == v else "NaN") for k, v in m.items()}
            ))
        mags_t = [x["dI_over_true_A"] for x in trials]
        mags_a = [x["dI_over_adc_A"] for x in trials]
        tset = [x["t_settling_ms"] for x in trials if x["t_settling_ms"] == x["t_settling_ms"]]
        tset_str = round(sum(tset) / len(tset), 3) if len(tset) == n_phase else "nan"
        jumps = [x["dv_jump_v"] for x in trials]
        idr = [x["integ_drift_during_off_A"] for x in trials]
        mt = summarize(mags_t)
        ma = summarize(mags_a)
        jt = summarize(jumps)
        name = ("HIZ/" if mode_off == MODE_HIZ else "LS_ON/") + tag
        cells.append(dict(
            cell=name, n=n_phase, T_off_ms=round(t_off * 1e3, 3),
            iq_bias_off_mean=round(sum(x["iq_bias_off_A"] for x in trials) / len(trials), 4),
            iq_rms_adc_off_mean=round(sum(x["iq_rms_err_adc_off_A"] for x in trials) / len(trials), 4),
            iq_rms_obs_off_mean=round(sum(x["iq_rms_err_obs_off_A"] for x in trials) / len(trials), 4),
            dI_over_true_mean=round(mt[0], 4), dI_over_true_ci95=round(mt[2], 4),
            dI_over_true_min=round(mt[3], 4), dI_over_true_max=round(mt[4], 4),
            dI_over_adc_mean=round(ma[0], 4), dI_over_adc_ci95=round(ma[2], 4),
            i_end_off_mean=round(sum(x["i_end_off_A"] for x in trials) / len(trials), 4),
            dI_over_above_boundary_mean=round(sum(x["dI_over_above_boundary_A"] for x in trials) / len(trials), 4),
            t_set_mean_ms=tset_str,
            t_set_settled_n=f"{len(tset)}/{n_phase}",
            dv_jump_mean_V=round(jt[0], 4), dv_jump_ci95_V=round(jt[2], 4),
            integ_drift_off_mean=round(sum(idr) / len(idr), 4),
        ))
        # 按切入电角度画序列：HIZ 画相对 iq* 真值超调；LS_ON 单独画扣除 ASC 边界电流后的额外超调（避免 8.9 A 直流偏移压扁 HIZ 尺度）
        if mode_off == MODE_HIZ:
            pts = sorted((phases[i] * 180 / PI, trials[i]["dI_over_true_A"]) for i in range(n_phase))
            series_hiz.append((name, PALETTE[tag], pts))

    write_csv(os.path.join(p.out_dir_res, "main_topology_strategy_summary.csv"),
              list(cells[0].keys()), cells)
    write_csv(os.path.join(p.out_dir_res, "main_topology_strategy_raw.csv"),
              list(raw_rows[0].keys()), raw_rows)
    write_svg_lines(os.path.join(p.out_dir_fig, "main_overshoot_vs_inj_angle.svg"),
                    f"HIZ overshoot (probe true) vs injection angle, T_off=2 ms, n={n_phase} phases",
                    "Injection electrical angle (deg)", "Peak overshoot I_peak - I_ref (A)", series_hiz)
    # LS_ON 扣除 ASC 边界后各策略额外超调几乎不随切入相位变化（A/B≈0.136 A、C/D≈0），数值在 CSV 报告，不单独画平坦重叠图。
    return cells, raw_rows


def run_duration_sweep(p):
    durations = [0.0002, 0.001, 0.002, 0.004]
    phases = [TWO_PI * m / 16 for m in range(16)]
    rows = []
    series = []
    for strat in (STRAT_A, STRAT_B, STRAT_D):
        pts = []
        cis = []
        for t_off in durations:
            ms = [run_trial(p, strat, MODE_HIZ, t_off_s=t_off, theta_inj_rad=th)[0] for th in phases]
            ov = [x["dI_over_true_A"] for x in ms]
            st = summarize(ov)
            n_set = sum(1 for x in ms if x["t_settling_ms"] == x["t_settling_ms"])
            rows.append(dict(
                strategy=strat, T_off_ms=round(t_off * 1e3, 3),
                lambda_RsToff_Ls=round(p.rs * t_off / p.ls, 4),
                gamma_weToff_rad=round(p.omega_e * t_off, 4),
                dI_over_true_mean=round(st[0], 4), dI_over_true_ci95=round(st[2], 4),
                dI_over_adc_mean=round(summarize([x["dI_over_adc_A"] for x in ms])[0], 4),
                integ_drift_off_mean=round(sum(x["integ_drift_during_off_A"] for x in ms) / len(ms), 4),
                t_set_mean_ms=(round(sum(x["t_settling_ms"] for x in ms if x["t_settling_ms"] == x["t_settling_ms"]) / n_set, 3) if n_set == 16 else "nan"),
                settled=f"{n_set}/16",
            ))
            pts.append((t_off * 1e3, st[0]))
            cis.append(st[2])
        series.append((f"Strategy {strat} (mean +/- 95% CI)", PALETTE[strat], pts, cis))
    write_csv(os.path.join(p.out_dir_res, "duration_sweep.csv"), list(rows[0].keys()), rows)
    write_svg_lines(os.path.join(p.out_dir_fig, "duration_sweep_overshoot.svg"),
                    "Overshoot vs interruption duration (HIZ, mean +/- 95% CI across 16 phases)",
                    "Interruption duration T_off (ms)", "Peak overshoot I_peak - I_ref (A)",
                    series)
    return rows


def run_observer_demo(p):
    _, rec = run_trial(p, STRAT_B, MODE_HIZ, t_off_s=0.004, theta_inj_rad=0.6, obs_use=False)
    off_rec = [r for r in rec if r["phase"] == "off"]
    rms_err_obs = math.sqrt(sum((r["iq_true"] - r["obs_iq"]) ** 2 for r in off_rec) / len(off_rec))
    rms_err_adc = math.sqrt(sum((r["iq_true"] - r["iq_adc"]) ** 2 for r in off_rec) / len(off_rec))
    in_bound = sum(1 for r in off_rec if abs(r["iq_true"] - r["obs_iq"]) <= r["obs_bound"]) / len(off_rec)
    rows = []
    series = [
        ("True iq (current-probe ref)", "#111111", []),
        ("ADC iq estimate (low-side shunt)", "#d62728", []),
        ("Topology observer iq_hat", "#1f77b4", []),
        ("Controller iq_ref", "#888888", []),
    ]
    t_inj = next(r["t"] for r in rec if r["phase"] == "off")
    t_off_ms = 4.0
    for i, r in enumerate(rec):
        if i % 5 != 0 and i != len(rec) - 1:
            continue
        t_ms = (r["t"] - t_inj) * 1e3
        if t_ms < -2.0 or t_ms > t_off_ms + 16.0:
            continue
        vals = [r["iq_true"], r["iq_adc"], r["obs_iq"], r["iq_ref"]]
        rows.append(dict(t_rel_inj_ms=round(t_ms, 3), phase=r["phase"],
                         iq_true_A=round(r["iq_true"], 4), iq_adc_A=round(r["iq_adc"], 4),
                         iq_obs_A=round(r["obs_iq"], 4), obs_bound_A=round(r["obs_bound"], 4),
                         iq_ref_used_A=round(r["iq_ref"], 4), integ_q=round(r["integ_q"], 4)))
        for s, v in zip(series, vals):
            s[2].append((t_ms, v))
    write_csv(os.path.join(p.out_dir_res, "observer_trace_4ms_B.csv"), list(rows[0].keys()), rows)
    write_svg_lines(os.path.join(p.out_dir_fig, "observer_vs_adc_4ms_B.svg"),
                    "q-axis current around a 4 ms HIZ interruption (strategy B): true vs ADC vs observer",
                    "Time relative to interruption start (ms)", "q-axis current iq (A)", series,
                    vlines=[(0.0, "off start"), (t_off_ms, "off end (4 ms)")])
    return dict(rms_err_obs_A=round(rms_err_obs, 4), rms_err_adc_A=round(rms_err_adc, 4),
                obs_within_simplified_bound_frac=round(in_bound, 4), n_off_samples=len(off_rec))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--f-ctrl", type=float, default=10000.0, help="Current-loop rate in Hz (default 10000 to match CTRL_TS_S)")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    sim_dir = os.path.dirname(here)
    p = Params(f_ctrl=args.f_ctrl)
    p.out_dir_res = os.path.join(sim_dir, "results")
    p.out_dir_fig = os.path.join(sim_dir, "figs")
    os.makedirs(p.out_dir_res, exist_ok=True)
    os.makedirs(p.out_dir_fig, exist_ok=True)

    # ---- 自检 1：COAST 半波削零映射 max(i,0) 的整周期平均为真值的 1/2（闭式解析核对） ----
    halfwave_checks = []
    for (id0, iq0) in [(0.0, 2.0), (0.4, 1.5), (1.0, 0.0)]:
        n = 20000
        sid = siq = ssum_hat = 0.0
        for k in range(n):
            th = TWO_PI * k / n
            al = id0 * math.cos(th) - iq0 * math.sin(th)
            be = id0 * math.sin(th) + iq0 * math.cos(th)
            ia, ib, ic = inv_clarke(al, be)
            ha, hb, hc = max(ia, 0.0), max(ib, 0.0), max(ic, 0.0)
            al_h, be_h = clarke(ha, hb, hc)
            hd, hq = park(al_h, be_h, th)
            sid += hd
            siq += hq
            ssum_hat += (ha + hb + hc)
        mid, miq = sid / n, siq / n
        halfwave_checks.append(dict(id=id0, iq=iq0, mean_id_hat=round(mid, 8), mean_iq_hat=round(miq, 8),
                                    expected_id=0.5 * id0, expected_iq=0.5 * iq0,
                                    ok=abs(mid - 0.5 * id0) < 1e-3 and abs(miq - 0.5 * iq0) < 1e-3))

    # ---- 自检 2：预研稳态判据（预热 60 ms 后 iq 误差 < 0.1 A） ----
    _, warm_rec = run_trial(p, STRAT_B, MODE_HIZ, t_off_s=0.002, theta_inj_rad=0.3, iq_ref_a=2.0)
    pre_ss_err = max(abs(r["iq_true"] - 2.0) for r in warm_rec if r["phase"] == "pre")
    kcl_max = max(abs(r["ia"] + r["ib"] + r["ic"]) for r in warm_rec)

    print("[1/3] Running main topology x strategy matrix (16 phases per cell)...")
    main_cells, _ = run_main_matrix(p)
    print("[2/3] Running T_off duration sweep...")
    sweep_rows = run_duration_sweep(p)
    print("[3/3] Running topology-observer demo & model self-checks...")

    obs_demo = run_observer_demo(p)
    d_hiz = next(c for c in main_cells if c["cell"] == "HIZ/D")
    b_hiz = next(c for c in main_cells if c["cell"] == "HIZ/B")
    a_hiz = next(c for c in main_cells if c["cell"] == "HIZ/A")

    all_checks_ok = (
        all(c["ok"] for c in halfwave_checks) and pre_ss_err < 0.1 and kcl_max < 1e-6 and
        d_hiz["dv_jump_mean_V"] < b_hiz["dv_jump_mean_V"] and d_hiz["dv_jump_mean_V"] < 0.05
    )
    checks_doc = {
        "all_passed": all_checks_ok,
        "model_parameters": p.diag_state(),
        "halfwave_mean_half_analytic_checks": halfwave_checks,
        "pre_interruption_max_iq_err_A": round(pre_ss_err, 5),
        "kcl_max_abs_sum_ia_ib_ic_A": round(kcl_max, 9),
        "observer_4ms_HIZ_comparison": obs_demo,
        "honest_notes": [
            "本模型为平均电压+分段续流参考模型，正常态未模拟载波级窄脉冲采样丢失；结果用于机理性预筛，正式论文数据须在 G4 功率台架上重采。",
            "策略 C 的斜坡速率预研假设为 100 A/s（爬升时间约 20 ms 量级），恢复观察窗为 50 ms；其表现对斜坡速率敏感，正式实验应做斜坡速率敏感性说明。",
            "转速在中断短窗口内按恒定 omega_e 近似，未耦合机械惯量 J；观测器误差上界的覆盖率取决于集总误差界 D 的选取。",
        ],
    }
    with open(os.path.join(p.out_dir_res, "model_checks.json"), 'w', encoding='utf-8', newline='\n') as f:
        json.dump(checks_doc, f, ensure_ascii=False, indent=2)
        f.write("\n")

    print("\n=== HIZ (COAST / BKIN OIS=0) 2 ms 主对照摘要（n=16 相位分层，探头真值口径 vs ADC 口径） ===")
    for c in main_cells:
        if c["cell"].startswith("HIZ"):
            print(f"{c['cell']:10s} offBias_q={c['iq_bias_off_mean']:+.3f} A offRMS_ADC={c['iq_rms_adc_off_mean']:.3f} A "
                  f"offRMS_obs={c['iq_rms_obs_off_mean']:.3f} A | dI_true={c['dI_over_true_mean']:+.4f} A "
                  f"dv_jump={c['dv_jump_mean_V']:.4f} V Tset={c['t_set_mean_ms']} ms")
    print("\nObserver 4 ms check:", obs_demo)
    print("Half-wave mean 1/2 checks:", [(c["id"], c["iq"], c["mean_id_hat"], c["mean_iq_hat"], c["ok"]) for c in halfwave_checks])
    print(f"pre_ss_err={pre_ss_err:.5f} A, kcl_max={kcl_max:.2e} A, ALL_CHECKS_PASSED={all_checks_ok}")

    if not all_checks_ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()

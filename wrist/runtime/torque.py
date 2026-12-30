"""力矩分配、跟踪修正与实际力矩观测。"""

from __future__ import annotations

import math
import time

from wrist.control.allocation import (
    TDA_INFEASIBLE,
    TDA_NO_NULL,
    TDA_PRELOAD_INFEASIBLE,
    allocation_step,
)
from wrist.control.coordinates import model_to_ui_torque, ui_to_model_torque
from wrist.control.force import (
    F_SENSOR_MIN_N,
    FORCE_OVERLOAD,
    FORCE_SENSOR_FAULT,
    FORCE_TDA_INFEASIBLE,
    tau_trim_step,
    wrist_force_v2_step,
)
from wrist.control.position import MODEL_AXIS_SIGN
from wrist.settings import ALPHA_WARN, TAU_TRIM_MAX


class TorqueMixin:
    def _cl_tick_force(self, roll: float, pitch: float) -> None:
        """把期望力矩转换到模型坐标，分配张力并计算增量。按本拍输出更新慢积分。"""
        p = self._force_params_v2(roll, pitch)
        if p is None:
            issue = self._force_geometry(roll, pitch)[1]
            self._stop_closed_loop("力控：" + (issue or "力矩分配参数非法"))
            return
        last = self._control_tension()
        if last is None:
            self._stop_closed_loop("力控：张力数据丢失")
            return
        age_ms = (time.perf_counter() - last[0]) * 1000.0
        acap = self._cl_fval("alpha_cap", 1.0, 0.05, 1.0)
        alloc = {}
        tki = self._cl_fval("tau_ki", 0.0, 0.0, 20.0)
        self._tau_trim_on = tki > 0.0
        enabled = self._torque_axes()
        for i in range(2):
            if not enabled[i] or not self._tau_trim_on:
                self._tau_trim[i] = 0.0
        tau_cmd = tuple(p.tau_d[i] + self._tau_trim[i] for i in range(2))

        def _solve(r_m, nd, tr, tp, tfl, fmin, fmax):
            tr_model, tp_model = ui_to_model_torque(*tau_cmd)
            fmax_alloc = self._effective_flimits()[1]
            if fmax_alloc <= fmin:
                return None, TDA_PRELOAD_INFEASIBLE, math.nan
            f_d, fl, al, info = allocation_step(
                r_m, nd, tr_model, tp_model, tfl, fmin, fmax_alloc, alpha_cap=acap
            )
            alloc.update(info)
            if f_d is not None:
                self._f_d_last = list(f_d)
            return f_d, fl, al

        values = self._lead_values() if self._in_gui_thread() else self._snapshot()
        model = self._parse_lead_model(values)
        trim, flags, alpha = wrist_force_v2_step(
            p, self._force_state, last[1], age_ms, self._cl_dt, _solve, use_length_ff=model is None
        )
        self._alloc_info = alloc
        self._imp_alpha = alpha
        self._alpha_limited = alpha < acap - 1e-9
        if flags & FORCE_OVERLOAD and not flags & FORCE_TDA_INFEASIBLE:
            self._trip_if_over(last, self._tension_limits())
            return
        if flags & FORCE_SENSOR_FAULT:
            self._stop_closed_loop(
                "力控：张力读数异常（物理不可能） ["
                + "/".join(f"{v:.1f}" for v in last[1])
                + f"] N，阈值 {F_SENSOR_MIN_N:g} N → 检查传感器接线/通道/零点"
            )
            return
        if flags & FORCE_TDA_INFEASIBLE:
            if flags & TDA_PRELOAD_INFEASIBLE:
                self._stop_closed_loop(
                    f"力控：该位姿下预紧无解 —— 预紧下限 {p.preload_n:g} N 与界限 "
                    f"[{p.f_min:g},{self._effective_flimits()[1]:g}] 及当前 n̂ 冲突（t·n̂ 落在界外）"
                    f"→ 检查预紧设置与实际姿态"
                )
            elif flags & TDA_INFEASIBLE:
                self._stop_closed_loop(
                    f"力控：该力矩在本位姿/本界限下不可实现"
                    f"（τ*=[{p.tau_d[0]:+.3f},{p.tau_d[1]:+.3f}] N·m，"
                    f"f∈[{p.f_min:g},{self._effective_flimits()[1]:g}]，min n̂={min(p.null_dir):.3f}）"
                    f"→ 减小目标力矩或摆离边界"
                )
            elif flags & TDA_NO_NULL:
                self._stop_closed_loop("力控：该位姿无全正零空间（力封闭失败）→ 把腕摆回可行域")
            else:
                self._stop_closed_loop(
                    f"力控：分配失败（flags={flags}）→ τ*=[{p.tau_d[0]:+.3f},{p.tau_d[1]:+.3f}] N·m"
                )
            return
        if self._alpha_limited and alpha < ALPHA_WARN:
            now = time.monotonic()
            if now - getattr(self, "_alpha_warn_last", 0.0) > 1.0:
                self._alpha_warn_last = now
                self._ctrl_status(
                    f"⚠ 目标超能力：填 |τ|={math.hypot(p.tau_d[0], p.tau_d[1]):.3f} N·m，"
                    f"本方向能力 {self._alloc_info.get('m_max', float('nan')):.3f} N·m"
                    f" → 已按能力上限运行（α={alpha:.3f}）",
                    log=False,
                )
                self._safety(
                    "TORQUE_ALPHA_DERATED",
                    alpha=round(alpha, 4),
                    m_max=round(self._alloc_info.get("m_max", 0.0), 4),
                )
        if trim is None:
            self._stop_closed_loop("力控：张力反馈无效或过期")
            return
        fb = self._tick.feedback
        # 观测器与指令提交分开。速度由相邻新帧计算，队列合帧不能造成位移追补。
        self._tick.lead_model = model
        self._tick.pi_request = tuple(
            round(x - y) for x, y in zip(trim, self._force_state.ff_counts)
        )
        self._tick.motion = self._geo_rate.sample(
            tuple(x[0] for x in fb.encoder),
            fb.now,
            p.ff_length,
            p.k_ff,
            model.filter_s if model else 0.02,
            feedback_at=(fb.tension[0], *(x[0] for x in fb.motor)),
        )
        if model is not None:
            if min(last[1]) <= 0:
                self._stop_closed_loop("协调前馈需要正张力，检查零点及预紧")
                return
            try:
                trim = self._coordinated_lead(model, p, trim, fb)
            except ValueError as exc:
                self._stop_closed_loop(f"协调前馈不可用，{exc}")
                return
        # 力控曲线通道：α + τ 目标（曲线由样本入口统一推实测 τ）
        now_rel = self._control_plot_time()
        self.channels["force_alpha"].buf.append(now_rel, alpha)
        tau = self._tau_meas(roll, pitch, last[1])  # 与张力/张紧模式同一入口（含几何缓存）
        tau_r = tau[0] if tau else 0.0
        tau_p = tau[1] if tau else 0.0
        self.channels["force_tau_roll_tgt"].buf.append(now_rel, p.tau_d[0])
        self.channels["force_tau_pitch_tgt"].buf.append(now_rel, p.tau_d[1])
        self._push_tension_tgt_curves(getattr(self, "_f_d_last", None))
        for i, ff_i in enumerate(self._force_state.ff_counts):
            self.channels[f"force_ff_{i + 1}"].buf.append(now_rel, float(ff_i))
        if not self._apply_force_step(trim, p.max_trim):
            return
        self._ff_len_ref = p.ff_length
        self._allocated_tau = tuple(alpha * x for x in tau_cmd)
        if tau is not None and tki > 0 and self._entry_ticket is None:
            for i in range(2):
                if not enabled[i]:
                    continue
                err = min(acap, alpha) * p.tau_d[i] - tau[i]
                blocked = self._alpha_limited or any(self._force_state.saturated)
                self._tau_trim[i], _ = tau_trim_step(
                    err,
                    self._tau_trim[i],
                    tki,
                    self._cl_dt,
                    TAU_TRIM_MAX,
                    freeze=blocked and err * tau_cmd[i] >= 0,
                )
        if self._cl_mode == "impedance" and getattr(self, "_imp_auto_on", False):
            self._imp_log_row(*self._imp_targets, tau)
        self._cl_tick_count = getattr(self, "_cl_tick_count", 0) + 1
        self._record_diag(3, roll, pitch, last[1], tau, p)
        if self._cl_tick_count % 6 == 0:
            fvals = last[1]
            tb = self._t_bound_note()
            info = getattr(self, "_alloc_info", {}) or {}
            t_used = float(info.get("t", p.preload_n))
            t_raised = t_used > p.preload_n + 1e-6
            m_max = info.get("m_max", float("nan"))
            # α 乘的是含修正的命令 tau_cmd（tau* + trim），不是原始 tau*
            tau_tgt = self._allocated_tau
            trim_txt = ""
            if (
                hasattr(self, "_tau_trim_on")
                and self._tau_trim_on
                and (abs(self._tau_trim[0]) > 1e-4 or abs(self._tau_trim[1]) > 1e-4)
            ):
                trim_txt = f"  τ修=[{self._tau_trim[0]:+.3f},{self._tau_trim[1]:+.3f}]"
            cap_txt = ""
            if self._cl_tick_count % 30 == 0:  # 每 0.3 s 刷一次能力显示
                cap_txt = "  " + self._capacity_note(
                    p.r_m, p.null_dir, p.preload_n, p.f_min, self._effective_flimits()[1]
                )
            imp_txt = ""
            head = "力矩控"
            if self._cl_mode == "impedance":
                head = "阻抗控"
                _w = getattr(self, "_imp_omega", (0.0, 0.0))
                _d = getattr(self, "_imp_d_tau", (0.0, 0.0))
                imp_txt = f"  ω=[{_w[0]:+.1f},{_w[1]:+.1f}]°/s  D·ė=[{_d[0]:+.3f},{_d[1]:+.3f}]N·m"
            lead = getattr(self._tick, "lead", None)
            if lead is not None:
                imp_txt += (
                    f"  协调前馈 γ={lead.gamma:.2f}"
                    if self._tick.motion.valid
                    else "  协调前馈等待新帧"
                )
            self._cl_status_set(
                head + "  请求[%+.3f,%+.3f]→分配[%+.3f,%+.3f]→估计[%+.3f,%+.3f]N·m"
                "  α=%.3f  m_max=%.3f  t=%.2fN%s  f=[%s]N  trim=[%s]c%s%s%s%s"
                % (
                    p.tau_d[0],
                    p.tau_d[1],
                    tau_tgt[0],
                    tau_tgt[1],
                    tau_r,
                    tau_p,
                    alpha,
                    m_max,
                    t_used,
                    ("↑" if t_raised else ""),
                    "/".join(f"{v:.2f}" for v in fvals),
                    "/".join(f"{v:+.0f}" for v in self._force_trim),
                    cap_txt,
                    (f"  {tb}" if tb else ""),
                    trim_txt,
                    imp_txt,
                )
            )

    @staticmethod
    def _roll_tau_sign() -> float:
        """保持虚功不变。UI 和模型之间的力矩与角度采用同一个正交变换。"""
        return MODEL_AXIS_SIGN[0]

    def _tau_meas(self, roll, pitch, fvals):
        """按实测姿态和张力计算 R·f，并转换回界面方向，单位 N·m。"""
        geo = self._force_geo(roll, pitch)
        if geo is None:
            return None
        out, _ = geo
        return model_to_ui_torque(
            *(sum(a * max(0.0, v) for a, v in zip(row, fvals)) for row in out.r_m)
        )

"""给定三缆目标张力或零空间预紧量，共用逐缆张力环。"""

from __future__ import annotations

import math
import time

import wrist.tuning.tension as wrist_autotune
from wrist.control.force import WristTensionParams, sine_target_step, wrist_tension_step


class TensionMixin:
    def _cl_tick_tension(self, roll: float, pitch: float) -> None:
        """读取逐缆目标或测试序列，用张力内环求位置增量。"""
        p = self._tension_params()
        if p is None:
            self._stop_closed_loop("张力控制：参数非法（含 trim方向格式）")
            return
        last = self._force_tick_prelude(roll, pitch, "张力控制")
        if last is None:
            return
        sine_txt = ""
        # 正弦和调参文件由 GUI 在闭环启动或运行中切换测试时创建。
        auto = self._cl_flag("__auto", self.cl_auto_tune_check)
        if (auto or self._cl_flag("__sine", self.cl_tension_sine_check)) and getattr(
            self, "_sine_log_fp", None
        ) is None:
            self._stop_closed_loop("张力测试记录不可用")
            return
        if auto:
            if self._auto_t0_pc is None:
                self._auto_t0_pc = time.perf_counter()
            t_auto = time.perf_counter() - self._auto_t0_pc
            fmin_e, fmax_e, _ok = self._effective_flimits()
            idx, name, kind, tgts, local = wrist_autotune.command_at(
                t_auto, f_min=fmin_e, f_max=fmax_e
            )
            if idx is None:
                if self._auto_next_round(p):
                    return
                self._stop_closed_loop(
                    f"🤖 自动调参完成（{wrist_autotune.stage_count()} 档 / "
                    f"{wrist_autotune.total_seconds():g}s，共 "
                    f"{getattr(self, '_auto_round', 0) + 1} 轮）—— 数据已保存"
                )
                return
            p = self._retarget(p, tgts)
            self._auto_stage = idx
            self._auto_kind = kind
            sine_txt = (
                f"  🤖{idx + 1}/{wrist_autotune.stage_count()} {name}"
                f" t={local:.1f}s → {tgts[0]:.2f}N"
            )
        # 手动正弦跟随（与自动调参互斥）
        elif self._cl_flag("__sine", self.cl_tension_sine_check):
            f_sine, why = self._tension_sine_targets(p.f_target)
            if f_sine is None:
                self._stop_closed_loop(f"正弦跟随：{why}")
                return
            p = self._retarget(p, f_sine)
            sine_txt = (
                f"  🔁A={self._cl_fval('sine_amp', 1.0, 0.0, 100.0):.2f}N"
                f" f={self._cl_fval('sine_hz', 0.5, 0.0, 20.0):.3f}Hz"
                f" t={time.monotonic() - (self._sine_t0 or time.monotonic()):.1f}s"
            )
        age_ms = (time.perf_counter() - last[0]) * 1000.0
        working = self._effective_flimits()[1]
        if max(p.f_target) > working:
            p = self._retarget(p, tuple(min(v, working) for v in p.f_target))
        trim, flags = wrist_tension_step(p, self._tension_state, last[1], age_ms, self._cl_dt)
        # 输出分解推曲线（P/I/D 各多少 counts，只观测）
        if trim is not None:
            now_rel = self._control_plot_time()
            st = self._tension_state
            for i in (1, 2, 3):
                self.channels[f"force_p_{i}"].buf.append(now_rel, float(st.p_counts[i - 1]))
                self.channels[f"force_i_{i}"].buf.append(now_rel, float(st.i_counts[i - 1]))
                self.channels[f"force_d_{i}"].buf.append(now_rel, float(st.d_counts[i - 1]))
                self.channels[f"force_ff_{i}"].buf.append(now_rel, float(st.ff_counts[i - 1]))
        ok, tau, n = self._force_tick_apply(
            "张力控制",
            p,
            trim,
            flags,
            last,
            roll,
            pitch,
            mode_id=1,
            f_target=getattr(p, "f_target", None),
        )
        if not ok:
            return
        # 正弦测试数据自动落盘（只在勾选时写；写失败自动关文件，不影响控制）
        if sine_txt and getattr(self, "_sine_log_fp", None) is not None:
            self._sine_log_row(
                roll,
                pitch,
                p.f_target,
                last[1],
                self._force_trim,
                stage=getattr(self, "_auto_stage", -1),
                kind=getattr(self, "_auto_kind", ""),
            )
        if n % 6 == 0:
            tb = self._t_bound_note()
            self._cl_status_set(
                "张力控  f=[%s]→[%s]N  τ=R·f=[%+.4f,%+.4f]N·m  trim=[%s]c%s%s"
                % (
                    "/".join(f"{v:.2f}" for v in last[1]),
                    "/".join(f"{v:.2f}" for v in p.f_target),
                    tau[0] if tau else 0.0,
                    tau[1] if tau else 0.0,
                    "/".join(f"{v:+.0f}" for v in self._force_trim),
                    f"  {tb}" if tb else "",
                    sine_txt,
                )
            )

    def _retarget(self, p, f_target):
        """在不改动基础增益的情况下更新本拍的测试目标。"""
        new = WristTensionParams.__new__(WristTensionParams)
        for name in WristTensionParams.__slots__:
            setattr(new, name, getattr(p, name, None))
        new.f_target = [float(v) for v in f_target]
        return new

    def _tension_sine_targets(self, base_target):
        """以三缆目标为中心生成正弦张力测试序列。"""
        try:
            amp = self._cl_fval("sine_amp", 1.0, 0.0, 100.0)
            hz = self._cl_fval("sine_hz", 0.5, 0.0, 20.0)
            phase = math.radians(self._cl_fval("sine_phase", 0.0, -360.0, 360.0))
        except (TypeError, ValueError):
            return None, "正弦参数读取失败"
        raw = self._cl_text("sine_sign", "1,1,1")
        try:
            signs = [float(v) for v in raw.replace("，", ",").split(",")]
            if len(signs) != 3:
                raise ValueError
            signs = [1.0 if v >= 0 else -1.0 for v in signs]
        except (TypeError, ValueError):
            return None, f"符号需 3 个 ±1（当前 {raw!r}）"
        now = time.monotonic()
        if getattr(self, "_sine_t0", None) is None:
            self._sine_t0 = now
        t = now - self._sine_t0
        fmin, fmax, _ok = self._effective_flimits()
        out = sine_target_step(base_target, amp, hz, phase, t, signs, fmin, fmax)
        if not out:
            return None, "正弦目标生成失败（参数或基值非法）"
        return out, ""

    def _tight_f_target(self, p) -> list:
        """把预紧标量转换成三路目标张力（N）。"""
        return [p.t_target * p.null_dir[i] for i in range(3)]

    def _cl_tick_tight(self, roll: float, pitch: float) -> None:
        """沿当前姿态的正零空间方向分配预紧量，再执行逐缆张力控制。"""
        p, issue = self._tight_params(roll, pitch)
        if p is None:
            self._stop_closed_loop(f"张紧控制：{issue}")
            return
        last = self._force_tick_prelude(roll, pitch, "张紧控制")
        if last is None:
            return
        age_ms = (time.perf_counter() - last[0]) * 1000.0
        f_d = self._tight_f_target(p)
        # 目标必须先过三缆阈值（可行域检查已保证 t* 区间，这里再兜一道）
        bad = [i for i in range(3) if not (p.f_min <= f_d[i] <= p.f_max)]
        if bad:
            self._stop_closed_loop(
                "张紧控制：目标越界 "
                + " ".join(f"C{i + 1}={f_d[i]:.2f}N" for i in bad)
                + f"（需在 [{p.f_min:g},{p.f_max:g}]）"
            )
            return
        tp = WristTensionParams(
            f_target=f_d,
            kp=p.kp,
            ki=p.ki,
            max_step=p.max_step,
            trim_sign=p.trim_sign,
            max_trim=p.max_trim,
            f_max=self._force_fmax(),
            deadband=p.deadband,
            i_term_lim=p.i_term_lim,
            kp3=self._cl_fval3("kp_f", p.kp, 0.0, 10000.0),
            ki3=self._cl_fval3("ki_f", p.ki, 0.0, 10000.0),
            max_step3=self._cl_fval3("max_step_f", p.max_step, 0.1, 2000.0),
            i_term_lim3=self._cl_fval3("i_term_lim", p.i_term_lim, 0.0, 1e6),
            reverse_reset_n=self._cl_fval("reverse_reset_n", 0.0, 0.0, 10.0),
        )
        trim, flags = wrist_tension_step(tp, self._tension_state, last[1], age_ms, self._cl_dt)
        ok, tau, n = self._force_tick_apply(
            "张紧控制", p, trim, flags, last, roll, pitch, mode_id=2, f_target=f_d
        )
        if not ok:
            return
        if n % 6 == 0:
            t_meas = sum(last[1][j] * p.null_dir[j] for j in range(3))
            tb = self._t_bound_note()
            self._cl_status_set(
                "张紧控  f=[%s]→[%s]N  t=%.2f→%.1fN  τ=[%+.4f,%+.4f]N·m  trim=[%s]c%s"
                % (
                    "/".join(f"{v:.2f}" for v in last[1]),
                    "/".join(f"{v:.1f}" for v in f_d),
                    t_meas,
                    p.t_target,
                    tau[0] if tau else 0.0,
                    tau[1] if tau else 0.0,
                    "/".join(f"{v:+.0f}" for v in self._force_trim),
                    f"  {tb}" if tb else "",
                )
            )

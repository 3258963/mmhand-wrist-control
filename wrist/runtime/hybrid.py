"""复位绳张力与另外两根绳的双轴位置控制。"""

from __future__ import annotations

import math
import time
from dataclasses import replace

import wrist.control.hybrid_solve as hybrid_solve
import wrist.geometry.model as geometry
import wrist.tuning.hybrid as hybrid_autotune
import wrist.tuning.tension as wrist_autotune
from wrist.channels import MOTOR_FOR_CABLE
from wrist.control.coordinates import pitch_model_deg
from wrist.control.hybrid import (
    C1TensionParams,
    HybridWristParams,
    c1_tension_target,
    coupling_ratios,
)
from wrist.control.position import MODEL_AXIS_SIGN, WristControlParams, wrist_control_step_pid
from wrist.geometry.model import PITCH, ROLL
from wrist.settings import MOTOR_SOFT_LIMIT
from wrist.ui.status import CL_FLAG_NAMES


class HybridMixin:
    def _c1_position_targets(self, pose):
        return tuple(
            float(self._c1_position_edits[key].text().strip() or value)
            for key, value in zip(("roll_tgt", "pitch_tgt"), pose)
        )

    def _hybrid_tension_fields(self):
        return {key: self._c1_position_edits[key].text() for key in self._hybrid_tension_labels}

    def _show_hybrid_return_selection(self) -> None:
        selected = self._hybrid_return_index
        for label, original in self._hybrid_tension_labels.values():
            label.setText(original.replace("C1", f"C{selected + 1}"))
        for i, motor in enumerate(MOTOR_FOR_CABLE):
            is_return = i == selected
            self._hybrid_pi_labels[i].setText(
                f"C{i + 1} / M{motor}" + (" · 复位" if is_return else "")
            )
            for edit in self._hybrid_pi_edits[i]:
                edit.setEnabled(not is_return)

    def _on_hybrid_return_changed(self, index: int) -> None:
        previous = self._hybrid_return_index
        if index == previous:
            return
        combo = self.cl_return_cable_combo
        if self.cl_enabled or index not in range(len(MOTOR_FOR_CABLE)):
            blocked = combo.blockSignals(True)
            combo.setCurrentIndex(previous)
            combo.blockSignals(blocked)
            return
        self._hybrid_tension_profiles[previous] = self._hybrid_tension_fields()
        self._hybrid_return_index = index
        for key, value in self._hybrid_tension_profiles[index].items():
            self._c1_position_edits[key].setText(value)
        self._show_hybrid_return_selection()
        self._c1_position_state.reset()
        self._c1_angle_state.reset()
        if self.preset_combo.currentText() == "混合调试":
            self._apply_preset(self.preset_combo.currentIndex())
        self._save_layout()

    def _restore_hybrid_settings(self, data) -> None:
        # 旧存档里的单套张力增益只迁给 C1。
        self._hybrid_tension_profiles[0] = self._hybrid_tension_fields()
        saved = data.get("hybrid_tension_profiles")
        if isinstance(saved, list):
            for profile, row in zip(self._hybrid_tension_profiles, saved):
                if isinstance(row, dict):
                    profile.update({key: str(row[key]) for key in profile if key in row})
        selected = data.get("hybrid_return_cable", 0)
        if not isinstance(selected, int) or selected not in range(len(MOTOR_FOR_CABLE)):
            selected = 0
        self._hybrid_return_index = selected
        blocked = self.cl_return_cable_combo.blockSignals(True)
        self.cl_return_cable_combo.setCurrentIndex(selected)
        self.cl_return_cable_combo.blockSignals(blocked)
        for key, value in self._hybrid_tension_profiles[selected].items():
            self._c1_position_edits[key].setText(value)
        gains = data.get("hybrid_angle_pi")
        if isinstance(gains, list):
            for edits, values in zip(self._hybrid_pi_edits, gains):
                if isinstance(values, list):
                    for edit, value in zip(edits, values):
                        edit.setText(str(value))
        axes = data.get("hybrid_ff_axes")
        if isinstance(axes, list):
            for check, value in zip(self._hybrid_ff_checks, axes):
                if isinstance(value, bool):
                    blocked = check.blockSignals(True)
                    check.setChecked(value)
                    check.blockSignals(blocked)
        solve_check = getattr(self, "cl_solve_check", None)
        solve_limit = data.get("hybrid_solve_limit", True)
        if solve_check is not None and isinstance(solve_limit, bool):
            blocked = solve_check.blockSignals(True)
            solve_check.setChecked(solve_limit)
            solve_check.blockSignals(blocked)
        self._show_hybrid_return_selection()

    def _read_c1_position_params(self):
        try:
            roll, pitch = self._c1_position_targets(self._wrist_pose_now() or (0.0, 0.0))
            v = {
                key: float(edit.text())
                for key, edit in self._c1_position_edits.items()
                if key not in ("roll_tgt", "pitch_tgt", "c1_pos_work_n")
            }
            if not all(map(math.isfinite, v.values())):
                return None
            gain_keys = ("pos_kp", "pos_ki", "c1_pos_kp", "c1_pos_ki")
            if not all(math.isfinite(v[key]) and v[key] >= 0.0 for key in gain_keys):
                return None
            defaults = (v["pos_kp"], v["pos_ki"]) * 2
            cable_pi = []
            for i, row in enumerate(self._hybrid_pi_edits):
                values = (
                    (0.0,) * 4
                    if i == self._hybrid_return_index
                    else tuple(
                        float(edit.text().strip() or default)
                        for edit, default in zip(row, defaults)
                    )
                )
                if not all(math.isfinite(value) and value >= 0.0 for value in values):
                    return None
                cable_pi.append((values[:2], values[2:]))
        except ValueError:
            return None
        ranges = {
            "pos_kd": (0, 10),
            "pos_ff": (0, 1),
            "pos_ff_pitch": (0, 1),
            "pos_step": (1, 2000),
            "pos_deadband": (0, 10),
            "pos_limit": (1, 90),
            "c1_pos_kd": (0, 10000),
            "c1_pos_ff": (0, 1),
            "c1_pos_step": (1, 2000),
            "c1_pos_travel": (1, 50000),
            "c1_pos_i_limit": (0, 2000),
            "c1_pos_min_n": (0, 200),
            "c1_pos_max_n": (1, 200),
        }
        if not all(lo <= v[key] <= hi for key, (lo, hi) in ranges.items()) or not all(
            -90.0 <= a <= 90.0 for a in (roll, pitch)
        ):
            return None
        target = v["c1_pos_target"]
        f_min, f_max, valid = self._effective_flimits()
        if not valid:
            return None
        if not (0.0 < target <= f_max and target >= f_min):
            return None
        angles = WristControlParams()
        angles.kp, angles.ki, angles.kd = v["pos_kp"], v["pos_ki"], v["pos_kd"]
        angles.ff_axis_gains = (v["pos_ff"], v["pos_ff_pitch"])
        angles.cable_pi = tuple(cable_pi)
        angles.ff_axes = tuple(check.isChecked() for check in self._hybrid_ff_checks)
        angles.max_step = int(v["pos_step"])
        angles.deadband_deg = v["pos_deadband"]
        angles.target_limit_deg = v["pos_limit"]
        angles.i_limit_deg = angles.target_limit_deg
        angles.soft_limit = MOTOR_SOFT_LIMIT
        angles.origin = [self._motor_origin.get(m) or 0 for m in MOTOR_FOR_CABLE]
        c1 = C1TensionParams(
            target_n=target,
            kp=v["c1_pos_kp"],
            ki=v["c1_pos_ki"],
            kd=v["c1_pos_kd"],
            ff_gain=v["c1_pos_ff"],
            max_step=int(v["c1_pos_step"]),
            travel=int(v["c1_pos_travel"]),
            i_limit=v["c1_pos_i_limit"],
            min_n=f_min,
            max_n=f_max,
        )
        solve_check = getattr(self, "cl_solve_check", None)
        solve_limit = bool(solve_check.isChecked()) if solve_check is not None else False
        return HybridWristParams(
            angles, roll, pitch, c1, self._hybrid_return_index, solve_limit=solve_limit
        )

    def _c1_position_feedback(self, f_max, return_cable=0):
        fb = getattr(self._tick, "feedback", None) or self._capture_feedback()
        issue = fb.tension_error()
        if issue:
            return None, None, issue
        for i, force in enumerate(fb.tension[1]):
            if force > f_max:
                return None, None, f"C{i + 1} 张力过载 {force:.2f} N（上限 {f_max:g} N）"
        reason = fb.motor_error(MOTOR_FOR_CABLE) or fb.pose_error()
        if reason:
            return None, None, reason
        return [int(v) for _, v in fb.motor], fb.tension, None

    def _c1_position_geometry(self, roll, pitch, return_cable=0):
        geo = self._force_geo(roll, pitch)
        if geo is None:
            return None
        model = geo[0]
        # 参与位置控制的两根绳必须能独立产生双轴修正。
        i, j = (i for i in range(len(MOTOR_FOR_CABLE)) if i != return_cable)
        a, b = model.r_m[ROLL][i], model.r_m[ROLL][j]
        c, d = model.r_m[PITCH][i], model.r_m[PITCH][j]
        if abs(a * d - b * c) <= 1e-6 * (a * a + b * b + c * c + d * d):
            return None
        return model

    MIX_STAGE_MANUAL = -1

    MIX_STAGE_DONE = -2

    def _c1_fval(self, key: str, default: float) -> float:
        """读「混合模式专用参数」某一框为 float（解析失败回默认）。"""
        try:
            txt = (
                self._c1_position_edits[key].text()
                if self._in_gui_thread()
                else self._snapshot()["__c1"][key]
            )
            return float(txt.strip() or default)
        except (KeyError, AttributeError, TypeError, ValueError):
            return float(default)

    def _c1_test_override(self, params):
        """把「混合正弦 / 混合自动调参」的目标覆盖到 params 上。

        Returns:
            `(params2, stage, kind, note, done)`
            · 都没开     → `(params, -1, "", "", False)`
            · 序列跑完   → `(params, -2, "done", "", True)`（调用方决定下一轮/停环）
        只改目标，不动增益（增益在轮末由 `_c1_auto_next_round` 写回界面）。
        """
        auto_on = self._cl_flag("__mix_auto", self.cl_c1_auto_check)
        sine_on = self._cl_flag("__mix_sine", self.cl_c1_sine_check)
        if not (auto_on or sine_on):
            return params, self.MIX_STAGE_MANUAL, "", "", False
        from dataclasses import replace as _rp

        c1_min, c1_max = params.c1.min_n, params.c1.max_n
        label = f"C{params.return_cable + 1}"
        if auto_on:
            if self._auto_t0_pc is None:
                self._auto_t0_pc = time.perf_counter()
            t_auto = time.perf_counter() - self._auto_t0_pc
            idx, name, kind, c1_n, roll_t, pitch_t, local = hybrid_autotune.command_at(
                t_auto,
                c1_base_n=params.c1.target_n,
                roll_base_deg=params.roll_target_deg,
                pitch_base_deg=params.pitch_target_deg,
                c1_min=max(0.2, c1_min),
                c1_max=c1_max,
                angle_limit_deg=self._c1_fval("pos_limit", 25.0),
            )
            if idx is None:
                return params, self.MIX_STAGE_DONE, "done", "", True
            self._auto_stage, self._auto_kind = idx, kind
            note = (
                f"  🤖{idx + 1}/{hybrid_autotune.stage_count()} {name.replace('C1', label)}"
                f" t={local:.1f}s {label}={c1_n:.2f}N R={roll_t:+.1f}° P={pitch_t:+.1f}°"
            )
            p2 = _rp(
                params,
                roll_target_deg=roll_t,
                pitch_target_deg=pitch_t,
                c1=_rp(params.c1, target_n=c1_n),
            )
            return p2, idx, kind, note, False

        amp = self._c1_fval("c1_sine_amp", 3.0)
        hz = self._c1_fval("c1_sine_hz", 0.25)
        sg = self._c1_fval("c1_sine_sign", 1.0)
        sg = 1.0 if sg >= 0.0 else -1.0
        ph = self._c1_fval("c1_sine_phase", 0.0)
        ang_hz = self._c1_fval("ang_sine_hz", 0.2)
        amp_r = self._c1_fval("ang_sine_roll", 0.0)
        amp_p = self._c1_fval("ang_sine_pitch", 0.0)
        if self._sine_t0 is None:
            self._sine_t0 = time.monotonic()
        t = time.monotonic() - self._sine_t0
        v = params.c1.target_n + sg * amp * math.sin(2.0 * math.pi * hz * t + math.radians(ph))
        v = max(max(0.0, c1_min), min(c1_max, v))
        roll_t = params.roll_target_deg
        pitch_t = params.pitch_target_deg
        if amp_r > 0.0 or amp_p > 0.0:
            s_a = math.sin(2.0 * math.pi * ang_hz * t)
            lim_a = abs(self._c1_fval("pos_limit", 25.0))
            roll_t = roll_t + amp_r * s_a
            pitch_t = pitch_t + amp_p * s_a
            roll_t = max(-lim_a, min(lim_a, roll_t))
            pitch_t = max(-lim_a, min(lim_a, pitch_t))
        ang_txt = f" R±{amp_r:g}°/P±{amp_p:g}°@{ang_hz:g}Hz" if (amp_r > 0.0 or amp_p > 0.0) else ""
        note = f"  🔁{label} {amp:.2f}N@{hz:.3f}Hz{ang_txt} t={t:.1f}s→{label} {v:.2f}N"
        p2 = _rp(
            params, c1=_rp(params.c1, target_n=v), roll_target_deg=roll_t, pitch_target_deg=pitch_t
        )
        return (p2, self.MIX_STAGE_MANUAL, "sine", note, False)

    def _apply_c1_autotune_gains(self, new) -> None:
        """把混合自动调参算出的增益写回界面（GUI 线程调用）。"""
        try:
            c1, ang = new["c1"], new["ang"]
            self._c1_position_edits["c1_pos_kp"].setText(hybrid_autotune.fmt([c1["kp"]]))
            self._c1_position_edits["c1_pos_ki"].setText(hybrid_autotune.fmt([c1["ki"]]))
            self._c1_position_edits["c1_pos_i_limit"].setText(hybrid_autotune.fmt([c1["itl"]]))
            self._c1_position_edits["c1_pos_kd"].setText(hybrid_autotune.fmt([c1["kd"]]))
            self._c1_position_edits["pos_kp"].setText(hybrid_autotune.fmt([ang["kp"]]))
            self._c1_position_edits["pos_ki"].setText(hybrid_autotune.fmt([ang["ki"]]))
        except (KeyError, AttributeError, TypeError):
            return
        self._refresh_cl_param_cache()

    def _c1_auto_next_round(self) -> bool:
        """混合自动调参一轮结束：读 CSV → 算指标 → 出新增益 → 是否再来一轮。"""
        path = getattr(self, "_sine_log_path", None)
        self._sine_log_close()
        rnd = getattr(self, "_auto_round", 0)
        max_rounds = int(max(1.0, min(6.0, self._c1_fval("c1_auto_rounds", 3.0))))
        rows = []
        try:
            _meta, data = wrist_autotune.read_csv(path) if path else (None, None)
            if data:
                rows = hybrid_autotune.metrics(data, self._hybrid_return_index)
        except (OSError, ValueError):
            rows = []
        if not rows:
            self._ctrl_status(
                "⚠ 混合自动调参：本轮数据读不到（stage 列缺失或太短）→ 结束", log=True
            )
            return False
        cur = {
            "c1": {
                "kp": self._c1_fval("c1_pos_kp", 5.0),
                "ki": self._c1_fval("c1_pos_ki", 0.0),
                "itl": self._c1_fval("c1_pos_i_limit", 5.0),
                "kd": self._c1_fval("c1_pos_kd", 0.0),
            },
            "ang": {"kp": self._c1_fval("pos_kp", 0.2), "ki": self._c1_fval("pos_ki", 0.0)},
        }
        new, notes, conv = hybrid_autotune.tune(rows, cur, max_rounds_hit=(rnd + 1 >= max_rounds))
        try:
            self._safety(
                "AUTOTUNE_ROUND",
                mode="c1_position",
                round=rnd + 1,
                max_rounds=max_rounds,
                converged=int(conv),
                return_cable=self._hybrid_return_index + 1,
                c1_kp=new["c1"]["kp"],
                c1_ki=new["c1"]["ki"],
                c1_itl=new["c1"]["itl"],
                c1_kd=new["c1"]["kd"],
                ang_kp=new["ang"]["kp"],
                ang_ki=new["ang"]["ki"],
            )
        except Exception:
            pass
        for note in notes:
            self._ctrl_status("🤖 " + note, log=True)
        if conv:
            self._ctrl_status("✅ 混合自动调参收敛（增益变化已小于阈值）", log=True)
            return False
        if rnd + 1 >= max_rounds:
            self._ctrl_status(f"⏹ 混合自动调参用完 {max_rounds} 轮", log=True)
            return False
        self._queue_gains(self._apply_c1_autotune_gains, new)
        self._c1_position_state.reset()
        self._c1_angle_state.reset()
        self._auto_t0_pc = None
        self._auto_stage = -1
        self._auto_kind = ""
        self._auto_round = rnd + 1
        # 新一轮要重开记录文件（否则上一轮的 stage 会接在一起，指标串档）
        self._ctrl_status(
            f"🔁 混合自动调参进入第 {self._auto_round + 1}/{max_rounds} 轮（增益已更新）", log=False
        )
        return True

    def _cl_tick_c1_position(self, roll: float, pitch: float) -> None:
        """检验三路张力，位置环控制两根绳，复位绳使用独立张力环。合并后一次下发。"""
        params = (
            self._read_c1_position_params()
            if self._in_gui_thread()
            else self._snapshot()["__hybrid"]
        )
        calib = self.wrist_calib
        if params is None or calib is None:
            self._stop_closed_loop("混合模式：专用参数或标定无效")
            return
        tens_ev, _ = self._tension_guard(roll, pitch)
        if (
            self._cl_stop_request is not None
            or not self._check_tension(tens_ev)
            or self._gain_pending
        ):
            return
        params, mix_stage, mix_kind, mix_note, mix_done = self._c1_test_override(params)
        if mix_done:
            if self._c1_auto_next_round():
                return
            self._stop_closed_loop(
                f"🧪 混合自动调参完成（{hybrid_autotune.stage_count()} 档 / "
                f"{hybrid_autotune.total_seconds():g}s）—— 数据已保存"
            )
            return
        return_cable = params.return_cable
        return_label = f"C{return_cable + 1}"
        angle_cables = [i for i in range(len(MOTOR_FOR_CABLE)) if i != return_cable]
        base, sample, reason = self._c1_position_feedback(self._force_fmax(), return_cable)
        if reason is not None:
            self._stop_closed_loop(f"混合模式：{reason}")
            return
        model = self._c1_position_geometry(roll, pitch, return_cable)
        if model is None:
            issue = self._force_geometry(roll, pitch)[1]
            self._stop_closed_loop("混合模式：" + (issue or "两根角度绳无法独立控制双轴"))
            return

        solve = hybrid_solve.solve(
            model.r_m,
            params.c1.target_n,
            params.c1.min_n,
            params.c1.max_n,
            return_cable=return_cable,
        )
        c1_params = params.c1
        solve_limited = False
        if solve is None or not solve.feasible:
            reason = "力臂矩阵奇异" if solve is None else solve.reason
            self._stop_closed_loop(
                f"混合模式：{reason} [{params.c1.min_n:g}, {params.c1.max_n:g}] N"
            )
            return
        if params.solve_limit:
            if solve.limited:
                c1_params = replace(params.c1, target_n=solve.f1_target_n)
                solve_limited = True
        if solve_limited != getattr(self, "_hybrid_solve_limited", False):
            self._hybrid_solve_limited = solve_limited
            self._safety(
                "HYBRID_SOLVE_LIMIT",
                on=int(solve_limited),
                ui_target=params.c1.target_n,
                used_target=c1_params.target_n,
                f1_lo=solve.f1_lo_n if solve is not None else None,
                f1_hi=(
                    (solve.f1_hi_n if math.isfinite(solve.f1_hi_n) else None)
                    if solve is not None
                    else None
                ),
            )

        roll_target, pitch_target = params.roll_target_deg, params.pitch_target_deg
        self._c1_cmd_tgt = (roll_target, pitch_target, c1_params.target_n)
        self._pose_command = (self._tick.feedback.now, *self._c1_cmd_tgt)
        sign = MODEL_AXIS_SIGN[0]
        angles = params.angles
        ff_gains = angles.ff_axis_gains
        ff_active = tuple(on and gain > 0.0 for on, gain in zip(angles.ff_axes, ff_gains))
        outputs, flags = wrist_control_step_pid(
            angles,
            calib,
            self._c1_angle_state,
            sign * roll,
            pitch_model_deg(pitch),
            sign * roll_target,
            pitch_model_deg(pitch_target),
            self._cl_dt,
            feedforward=False,
            base_counts=base,
            chord_from_fb=any(ff_active),
            measured_geometry=True,
        )
        if outputs is None:
            self._stop_closed_loop("混合模式：双轴位置指令无效")
            return

        force_time, forces = sample
        force = forces[return_cable]
        tension_output = c1_tension_target(
            c1_params,
            self._c1_position_state,
            force_n=force,
            force_time=force_time,
            length_m=model.s_m[ROLL][return_cable] + model.s_m[PITCH][return_cable],
            counts=base[return_cable],
            origin=angles.origin[return_cable],
            spool_k=calib.k_counts_per_m[return_cable],
            dt=self._cl_dt,
        )
        if tension_output is None:
            self._stop_closed_loop(f"混合模式：{return_label} 实测位置超出专用行程或张力指令无效")
            return

        targets = list(base)
        targets[return_cable] = tension_output.counts
        pos_limited = False
        for i in angle_cables:
            step = outputs[i] - base[i]
            pos_limited |= abs(step) > angles.max_step
            targets[i] = base[i] + max(-angles.max_step, min(angles.max_step, step))
        signs = self._force_trim_sign()
        if signs is None:
            self._stop_closed_loop("混合模式：缆绳标定方向无效")
            return
        for i, sign in enumerate(signs):
            if self._blocked_pull(i, targets[i] - base[i], sign):
                targets[i] = base[i]
                if i == return_cable:
                    self._c1_position_state.i_counts = min(0.0, self._c1_position_state.i_counts)
                    self._c1_position_state.residual = 0.0
                else:
                    pos_limited = True
        outs = {
            m: target
            for m, target in zip(MOTOR_FOR_CABLE, targets)
            if m in self._cl_motor_on and target != self.targets.get(m)
        }
        sent = bool(outs) and self._send_motor_batch(outs)
        if outs and not sent:
            self._stop_closed_loop("混合模式指令发送失败")
            return
        if sent:
            self.targets.update(outs)

        now = time.perf_counter()
        rel = now - self.t0
        applied = [self.targets.get(m) for m in MOTOR_FOR_CABLE]
        for m, target in zip(MOTOR_FOR_CABLE, applied):
            if target is not None:
                self.channels[f"m{m}_tgt"].buf.append(rel, target)
        force_age_ms = (now - force_time) * 1000.0
        return_fields = (
            c1_params.target_n,
            tension_output.pid_counts,
            tension_output.ff_counts,
            c1_params.ff_gain,
            int(tension_output.step_limited),
            int(tension_output.travel_limited),
        )
        # 旧列继续表示物理 C1，角色相关的通用列另列。
        c1_fields = return_fields if return_cable == 0 else (math.nan,) * len(return_fields)
        shared_ff_gain = ff_gains[0] if ff_gains[0] == ff_gains[1] else math.nan
        self._tick.diag = (
            rel,
            roll,
            pitch,
            roll_target,
            pitch_target,
            forces[0],
            c1_fields[0],
            *applied,
            *base,
            c1_fields[1],
            c1_fields[2],
            shared_ff_gain,
            c1_fields[3],
            flags,
            c1_fields[4],
            c1_fields[5],
            int(pos_limited) if return_cable == 0 else math.nan,
            force_age_ms if return_cable == 0 else math.nan,
            int(bool(sent)),
            *forces[1:],
            return_cable + 1,
            force,
            *return_fields,
            int(pos_limited),
            force_age_ms,
            *(int(on) for on in ff_active),
            *ff_gains,
        )
        self._c1_diag_rows.append(self._tick.diag)
        if mix_note and getattr(self, "_sine_log_fp", None) is not None:
            force_targets = [math.nan] * len(MOTOR_FOR_CABLE)
            force_targets[return_cable] = c1_params.target_n
            self._sine_log_row(
                roll,
                pitch,
                force_targets,
                forces,
                [float(t - b) if t is not None else 0.0 for t, b in zip(targets, base)],
                stage=mix_stage,
                kind=mix_kind,
                angle_tgt=(roll_target, pitch_target),
                c1_tgt=c1_params.target_n if return_cable == 0 else None,
            )
        if self._cl_beat % 6 == 0:
            notes = []
            if tension_output.travel_limited:
                notes.append(f"{return_label} 行程限幅")
            if tension_output.step_limited:
                notes.append(f"{return_label} 步长限幅")
            if pos_limited:
                notes.append("角度绳步长限幅")
            notes.extend(name for bit, name in CL_FLAG_NAMES if flags & bit)
            suffix = f"  ⚠{'、'.join(notes)}" if notes else ""
            coup_txt = ""
            try:
                _dr, _dp = self.wrist_calib.zero_offset_deg
                _nd = geometry.positive_null_direction(
                    math.radians(MODEL_AXIS_SIGN[0] * roll + _dr),
                    math.radians(pitch_model_deg(pitch) + _dp),
                    out_model=model,
                )
                _cp = coupling_ratios(_nd, return_cable) if _nd is not None else None
                if _cp is not None:
                    share, *ratios = _cp
                    detail = "/".join(
                        f"C{i + 1}{gain:+.1f}" for i, gain in zip(angle_cables, ratios)
                    )
                    coup_txt = f"  {return_label}预紧{share:.2f}(+1N→{detail}N)"
                    if share < 0.20:
                        coup_txt += "⚠耦合重"
            except Exception:
                coup_txt = ""
            tgt_txt = f"{c1_params.target_n:.2f}"
            if solve_limited:
                tgt_txt += f"(界面{params.c1.target_n:.2f})"
            solve_txt = ""
            if solve is not None:
                shown = solve
                if solve_limited:
                    _actual = hybrid_solve.solve(
                        model.r_m,
                        c1_params.target_n,
                        params.c1.min_n,
                        params.c1.max_n,
                        return_cable=return_cable,
                    )
                    if _actual is not None and _actual.feasible:
                        shown = _actual
                solve_txt = "  " + hybrid_solve.describe(shown, return_cable)
                if solve_limited:
                    solve_txt += "⚠已限幅"
            self._cl_status_set(
                f"混合控制  {return_label} {force:.2f}→{tgt_txt} N  "
                f"ROLL {roll:+.2f}→{roll_target:+.2f}°  "
                f"PITCH {pitch:+.2f}→{pitch_target:+.2f}°{suffix}{solve_txt}{coup_txt}{mix_note}"
            )

"""闭环每拍的反馈检查、模式分派和位置控制。"""

from __future__ import annotations

import math
import time
from collections import deque
from types import MappingProxyType

from wrist.channels import MOTOR_FOR_CABLE, WRIST_ENCODERS
from wrist.control.coordinates import pitch_model_deg, pitch_ui_range
from wrist.control.force import STALE_MS
from wrist.control.position import MODEL_AXIS_SIGN, wrist_control_step_pid
from wrist.feedback.snapshot import POSE_MAX_S, Feedback
from wrist.feedback.tension import TENSION_OVERLOAD, TENSION_SLACK, TENSION_STALE
from wrist.modes import FORCE_MODES, TORQUE_MODES
from wrist.settings import SERVO_TARGETS
from wrist.ui.status import CL_FLAG_NAMES


class LoopMixin:
    def _control_plot_time(self):
        """目标曲线用实际控制拍时刻，不借用上次 GUI 排空队列的时间。"""
        fb = getattr(self._tick, "feedback", None)
        if fb is not None and self.t0 is not None:
            return fb.now - self.t0
        return self._latest_t or 0.0

    def _capture_feedback(self, *, control=False):
        """同一拍的校验、计算与输出共享同一批实测数据。"""
        live = getattr(self.rx_thread, "feedback", None)
        if live is not None:
            # 从未收齐或已经过期时仍返回这一会话的无效值，严禁回退到图表缓存。
            return live.snapshot(self._tension_last, control=control)
        # 无接收线程的离线回放兼容路径。
        with self._feedback_lock:
            t0 = self.t0 if self.t0 is not None else math.nan

            def sample(name):
                rel, value = self.channels[name].buf.last_sample()
                return t0 + rel, value

            encoder = tuple(
                (*sample(f"enc_raw_{j}"), self._enc_filt_raw[j]) for j in WRIST_ENCODERS
            )
            motor = tuple(sample(f"m{m}_abs") for m in MOTOR_FOR_CABLE)
            last = self._tension_last
            return Feedback(
                time.perf_counter(),
                encoder,
                motor,
                (last[0], tuple(last[1])) if last is not None else None,
                self._status_rx_at,
                MappingProxyType(dict(self.status_info)),
                tuple(self.last_servo_abs_all or ()),
                tuple(sample(f"m{m}_speed") for m in MOTOR_FOR_CABLE),
            )

    def _feedback_error(self, fb, motors, expected_mask=None):
        reason = fb.motor_error(motors, expected_mask) or fb.pose_error()
        if reason:
            return reason
        if expected_mask is not None:
            reason = self._generation_guard.check(fb.status, fb.now)
            if reason:
                return reason
        if self._in_gui_thread():
            return self._parameter_error(self._lead_values())
        return self._snapshot().get("__error", "未生成参数快照")

    def _show_position_warning(self, missing):
        active = self.cl_enabled and self._cl_mode == "position" and missing
        if active != getattr(self, "_position_warning", False):
            self._position_warning = active
            self.cl_tension_warning.setVisible(active)
            self._safety("POSITION_TENSION_WARNING", active=int(active))

    def _check_tension(self, ev):
        issue = self._tick.feedback.tension_error()
        if ev is not None and ev.flags & TENSION_OVERLOAD:
            return False
        if self._cl_mode == "position":
            missing = bool(issue or ev is None or ev.flags & TENSION_STALE)
            if missing != getattr(self, "_position_warning", False):
                self._ui_call(self._show_position_warning, missing)
            return True
        if issue or ev is None or ev.flags & TENSION_STALE:
            self._stop_closed_loop(issue or "张力反馈无效或过期")
            return False
        return True

    def _control_tension(self):
        fb = getattr(self._tick, "feedback", None)
        return fb.tension if fb is not None else self._tension_last

    def _cl_tick(self) -> None:
        """记录实际周期和超时情况，调用一次控制计算。名义周期 10 ms。"""
        now_pc = time.perf_counter()
        prev = getattr(self, "_cl_tick_ts", None)
        self._cl_tick_ts = now_pc
        self._cl_dt = 0.01 if prev is None else min(max(now_pc - prev, 0.001), 0.05)
        self._cl_beat = getattr(self, "_cl_beat", 0) + 1
        if self._cl_beat % 50 == 0:  # ~2Hz 取证快照（张力+目标+模式），出事可回放
            self._safety("CL_TICK")
        # 节拍统计：最近 100 拍的间隔 → 实测 Hz / 抖动 / 追补比例
        try:
            dts = getattr(self, "_cl_dt_hist", None)
            if dts is None:
                dts = self._cl_dt_hist = deque(maxlen=100)
            if prev is not None:
                dts.append(now_pc - prev)  # 统计用真实间隔，积分仍用受限 dt
            if self._cl_beat % 100 == 0 and len(dts) >= 20:
                arr = list(dts)
                mean = sum(arr) / len(arr)
                mx = max(arr)
                burst = sum(1 for v in arr if v < 0.002) / len(arr)
                self._cl_hz = 1.0 / mean if mean > 0 else 0.0
                self._safety(
                    "CL_RATE",
                    hz=round(1.0 / mean, 2),
                    dt_med=round(sorted(arr)[len(arr) // 2] * 1000.0, 2),
                    dt_max=round(mx * 1000.0, 2),
                    burst_pct=round(burst * 100.0, 1),
                )
        except Exception:
            pass
        t_tick0 = time.perf_counter()
        experiment = self._experiment
        try:
            self._tick.snap = self._cl_snap
            self._tick.feedback = self._capture_feedback(control=True)
            self._cl_abs_seq = self._tick.feedback.abs_seq
            sample = self._tick.feedback.tension
            if not (
                sample
                and 0 <= self._tick.feedback.now - sample[0] <= STALE_MS / 1000
                and self._trip_if_over(sample, self._tension_limits())
            ):
                self._run_control_step()
            if self._cl_mode in TORQUE_MODES and not getattr(self._tick, "recorded", False):
                self._record_rejected_force_tick()
            self._last_tick_at = time.monotonic()
        finally:
            fb = getattr(self._tick, "feedback", None)
            if experiment is not None and fb is not None:
                row = getattr(self._tick, "diag", None)
                commands = tuple(self.targets.get(m) for m in SERVO_TARGETS) if row else (None,) * 3
                ticket = getattr(self._tick, "ticket", None)
                experiment.put(
                    "control",
                    fb.now,
                    (
                        fb,
                        self._cl_beat,
                        self._cl_dt * 1000,
                        self._cl_stop_request is not None,
                        row,
                        getattr(self._tick, "force_targets", (None,) * 3),
                        commands,
                        getattr(ticket, "record", None),
                    ),
                )
            self._tick.__dict__.clear()
            cost = (time.perf_counter() - t_tick0) * 1000.0
            self._cl_cost_ms = cost
            if self._cl_beat % 100 == 0:
                try:
                    self._safety("CL_COST", ms=round(cost, 2))
                except Exception:
                    pass

    def _run_control_step(self):
        # 串口线程成功写完整帧后才提交张力积分。重复目标沿用已有的发送凭证。
        """锁定本拍反馈和参数，按发送结果处理控制状态与实验记录。"""
        if self._cl_mode == "c1_position":
            state = self._c1_position_state
            pending = self._last_ticket
            if pending is not None and pending[0].is_set():
                _, state.i_counts, state.residual = pending
                self._last_ticket = None
            before = state.i_counts, state.residual
            self._cl_tick_body()
            ticket = getattr(self._tick, "ticket", None)
            if ticket is not None:
                self._last_ticket = (ticket, state.i_counts, state.residual)
            if self._cl_stop_request is not None or self._last_ticket is not None:
                state.i_counts, state.residual = before
            return
        if self._cl_mode not in FORCE_MODES:
            self._cl_tick_body()
            return
        state = self._force_state if self._cl_mode in TORQUE_MODES else self._tension_state
        pending = self._last_ticket
        if pending is not None and pending[0].is_set():
            (_, state.integ, state.resid, state.e_side, self._tau_trim, self._ff_len_ref) = pending
            self._last_ticket = None
        before = (
            state.integ[:],
            state.resid[:],
            state.e_side[:],
            self._tau_trim[:],
            self._ff_len_ref,
        )
        self._cl_tick_body()
        ticket = getattr(self._tick, "ticket", None)
        if ticket is not None:
            self._last_ticket = (
                ticket,
                state.integ,
                state.resid,
                state.e_side,
                self._tau_trim,
                self._ff_len_ref,
            )
        if self._cl_stop_request is not None or self._last_ticket is not None:
            (state.integ, state.resid, state.e_side, self._tau_trim, self._ff_len_ref) = before
            if self._cl_mode in ("impedance", "force"):
                for i, on in enumerate(self._torque_axes()):
                    if not on:
                        self._tau_trim[i] = 0.0

    def _cl_tick_body(self) -> None:
        """检查活动域与反馈并计算相对姿态。混合模式自行校验三缆，其余模式先走公共检查。"""
        if not self.armed or not self.connected:
            self._stop_closed_loop("连接/使能丢失")
            return
        fb = self._tick.feedback
        reason = self._feedback_error(fb, self._cl_motor_on, self._cl_active_mask)
        if reason:
            self._stop_closed_loop(reason)
            return
        if self._cl_stop_request is not None:
            return
        raw16, raw17 = (sample[2] for sample in fb.encoder)
        if raw16 is None or raw17 is None:
            self._stop_closed_loop("磁编无数据")
            return

        roll = self._angle_delta(self._axis_deg(16, raw16), self.angle_baseline[16])
        pitch = self._angle_delta(self._axis_deg(17, raw17), self.angle_baseline[17])
        if self._cl_mode == "c1_position":
            if self._cl_flag("__record_on", self.cl_record_check):
                self._record_calib_row(roll, pitch)
            self._cl_tick_c1_position(roll, pitch)
            return

        prm = self._cl_param_cache if self._in_gui_thread() else self._snapshot()["__position"]
        if prm is None and self._in_gui_thread():
            # 直接调用（测试/单步）时没有 GUI 定时快照 → 当场生成一份
            prm = self._cl_param_cache = self._read_cl_params()
        if prm is None:
            self._stop_closed_loop("参数未就绪（GUI 快照未生成）")
            return
        roll_tgt = self._cl_fval("roll_tgt", 0.0, -90.0, 90.0)  # 目标框即时生效（输入路径）
        pitch_tgt = self._cl_fval("pitch_tgt", 0.0, -90.0, 90.0)
        # 界面 pitch 的可用行程（按 PITCH_MODEL_SIGN 镜像）∩ 限幅：先夹一次，
        # 免得状态行显示"→+30"而实际被模型钳到 +25（所见即所算）。
        _lo_p, _hi_p = pitch_ui_range()
        _lo_p = max(_lo_p, -prm.target_limit_deg)
        _hi_p = min(_hi_p, prm.target_limit_deg)
        pitch_tgt = max(_lo_p, min(_hi_p, pitch_tgt))
        if self._cl_flag("__record_on", self.cl_record_check):
            self._record_calib_row(roll, pitch)

        tens_ev, tens_txt = self._tension_guard(roll, pitch)
        if (
            self._cl_stop_request is not None
            or not self._check_tension(tens_ev)
            or self._gain_pending
        ):
            return
        if self._entry_ticket is not None:
            if not self._entry_ticket.is_set():
                # 运动队列为最新帧覆盖。首帧必须写出才允许第二拍接管。
                if (
                    self._entry_ticket.record.result < 0
                    or time.perf_counter() - self._entry_ticket.record.queued > POSE_MAX_S
                ):
                    self._stop_closed_loop("启动保持帧未写出")
                return
            self._entry_ticket = None
        tens_note = ""
        if tens_ev is not None:
            if tens_ev.flags & TENSION_STALE:
                tens_note = "  τ:样本过期"
            else:
                # roll 分量换回 UI 约定（与 τ 目标框/状态行同号），见 `_tau_meas`
                _s_r = self._roll_tau_sign()
                tens_note = (
                    f"  τ={_s_r * tens_ev.tau_roll_nm:+.3f}/"
                    f"{tens_ev.tau_pitch_nm:+.3f}N·m"
                    + (f" {tens_txt}" if tens_txt else "")
                    + ("  ⚠松绳" if tens_ev.flags & TENSION_SLACK else "")
                )
            if tens_ev.flags & TENSION_OVERLOAD:
                return
        elif tens_txt:
            tens_note = f"  {tens_txt}"  # 阈值非法守卫未启用：显式示警，不再静默

        if self._cl_mode == "impedance":
            self._cl_tick_impedance(roll, pitch)  # 阻抗外环 → 力矩内环
            return
        if self._cl_mode == "force":
            self._cl_tick_force(roll, pitch)  # 力矩模式分支
            return
        if self._cl_mode == "tension":
            self._cl_tick_tension(roll, pitch)  # 张力模式分支
            return
        if self._cl_mode == "tight":
            self._cl_tick_tight(roll, pitch)  # 张紧模式分支
            return

        if self._cl_mode != "position":
            self._stop_closed_loop(f"未知控制模式 {self._cl_mode}")
            return
        self._cl_tick_position(roll, pitch, roll_tgt, pitch_tgt, prm, tens_note)

    def _cl_tick_position(self, roll, pitch, roll_tgt, pitch_tgt, prm, tens_note) -> None:
        """位置环以本拍实测位置为基准，逐缆限制目标领先量。"""
        fb = self._tick.feedback
        if self.wrist_calib is None:
            self._stop_closed_loop("位置模式：缺少 k/R 换算参数（标定对象被清空）")
            return
        base = [self._motor_pos_now(m) for m in SERVO_TARGETS]
        s_r = MODEL_AXIS_SIGN[0]
        outputs, flags = wrist_control_step_pid(
            prm,
            self.wrist_calib,
            self._pos_pid_state,
            s_r * roll,
            pitch_model_deg(pitch),
            s_r * roll_tgt,
            pitch_model_deg(pitch_tgt),
            self._cl_dt,
            feedforward=False,
            base_counts=base,
            chord_from_fb=self._cl_flag("__ff_on", self.cl_ff_check),  # 前馈总开关
            roll_enabled=self._cl_flag("__roll_on", self.cl_roll_check),
            pitch_enabled=self._cl_flag("__pitch_on", self.cl_pitch_check),
        )
        limits = self._cl_fval3("max_step_f", prm.max_step, 0.1, 2000.0)
        if limits is None:
            self._stop_closed_loop("位置逐缆限幅非法")
            return
        if outputs is None:
            self._stop_closed_loop(f"位置控制计算失败 flags={flags}")
            return
        if outputs is not None:
            self._pose_command = (fb.now, roll_tgt, pitch_tgt, None)
            now_rel = self._control_plot_time()
            raw = {}
            signs = self._force_trim_sign()
            if signs is None:
                self._stop_closed_loop("位置模式：缆绳标定方向无效")
                return
            for i, (m, out) in enumerate(zip(SERVO_TARGETS, outputs)):
                if m not in self._cl_motor_on:  # 未勾选的缆不推曲线/不下发
                    continue
                max_step = max(1, int(round(limits[i])))
                step = max(-max_step, min(max_step, out - base[i]))
                raw[m] = base[i] if self._blocked_pull(i, step, signs[i]) else base[i] + step
            outs = {m: v for m, v in raw.items() if v != self.targets.get(m)}
            if self._send_motor_batch(outs):
                self.targets.update(outs)
            elif outs:
                self._stop_closed_loop("位置指令发送失败")
                return
            for m in self._cl_motor_on:
                v = self.targets.get(m)
                if v is not None:
                    self.channels[f"m{m}_tgt"].buf.append(now_rel, float(v))
            # 2 Hz 取证：下发目标 vs 实测 vs 角度。位置模式"跑一下不动"时，
            # 看这三个量谁不动就能定位（目标没变=进死区/被限幅；实测没跟=
            # 舵机/固件没执行；角度没变=绳松/几何）。
            if self._cl_beat % 50 == 0:
                self._safety(
                    "POS_TICK",
                    tgt={m: self.targets.get(m) for m in SERVO_TARGETS},
                    meas={m: self._motor_pos_now(m) for m in SERVO_TARGETS},
                    ang=(round(roll, 2), round(pitch, 2)),
                    tgt_ang=(round(roll_tgt, 2), round(pitch_tgt, 2)),
                    flags=int(flags),
                )
            # 位置模式诊断（20 Hz）：给「🔬 诊断 CSV」用，调 PID 时看响应
            manual = getattr(self, "_cl_tick_count", 0) % 5 == 0
            if manual or self._experiment is not None:
                self._tick.diag = (
                    now_rel,
                    roll,
                    pitch,
                    roll_tgt,
                    pitch_tgt,
                    self.targets.get(27),
                    self.targets.get(28),
                    self.targets.get(29),
                    self._motor_pos_now(27),
                    self._motor_pos_now(28),
                    self._motor_pos_now(29),
                )
                if manual:
                    self._pos_diag_rows.append(self._tick.diag)
        self._cl_tick_count = getattr(self, "_cl_tick_count", 0) + 1
        if self._cl_tick_count % 6 == 0:
            warns = "".join(name for bit, name in CL_FLAG_NAMES if flags & bit)
            state = (
                "保持(硬错误)" if outputs is None else "跟踪中" + (f" ⚠{warns}" if warns else "")
            )
            r_on = self._cl_flag("__roll_on", self.cl_roll_check)
            p_on = self._cl_flag("__pitch_on", self.cl_pitch_check)
            both = r_on and p_on
            only = (
                ""
                if both
                else (" [仅ROLL环]" if r_on else (" [仅PITCH环]" if p_on else " [两轴均关：不动]"))
            )
            if self._tick.feedback.tension_error():
                tens_note = "  ⚠ 张力保护不完整，位置模式降级运行"
            self._cl_status_set(
                f"{self._pos_loop_name()} {state}  "
                f"ROLL {roll:+6.2f}→{roll_tgt:+6.2f}°  "
                f"PITCH {pitch:+6.2f}→{pitch_tgt:+6.2f}°{only}{tens_note}"
            )
        return

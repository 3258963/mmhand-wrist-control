"""闭环准入、初始状态、停环与保持。"""

from __future__ import annotations

import math
import time
from collections import deque

import wrist.control.hybrid_solve as hybrid_solve
import wrist.runtime.workers as workers
import wrist.settings as settings
import wrist.ui.theme as AT
from wrist.channels import MOTOR_FOR_CABLE, WRIST_ENCODERS
from wrist.control.allocation import preload_window
from wrist.control.force import STALE_MS
from wrist.feedback.snapshot import P4_MAX_S, POSE_MAX_S, GenerationGuard
from wrist.hardware.p4.generated_upper_protocol import MOTOR_COUNT as P4_MOTOR_COUNT
from wrist.hardware.p4.protocol import build_motor_pos_abs_cmd
from wrist.modes import FORCE_MODES, MODE_NAMES, TORQUE_MODES
from wrist.settings import CL_LOOP_PERIOD_S, SERVO_TARGETS
from wrist.ui.dialogs import RejectDialog


class LifecycleMixin:
    def _toggle_closed_loop(self) -> None:
        if self.cl_enabled:
            self._stop_closed_loop("手动停止", popup=False)
            return
        if not self.armed:
            self._want_closed_loop = True
            self._ctrl_status("闭环启动：先自动使能…")
            self._on_enable_direct()
            return
        self._start_closed_loop()

    def _start_cl_gate_reason(self, feedback=None):
        """检查公共条件以及当前模式的标定、反馈、几何和使能要求。通过时返回 None。"""
        if self._cl_mode not in MODE_NAMES:
            return "未知控制模式，禁止启动"
        if self._lease_blocked or self._protect_trip is not None:
            return "保护已锁定，请检查反馈后手动重新使能"
        if self._release_plan:
            return "松绳尚未完成，禁止启动闭环"
        if self._cl_loop is not None and self._cl_loop.isRunning():
            return "上一次闭环尚未退出"
        for j in WRIST_ENCODERS:
            if self.angle_baseline[j] is None:
                v = self.channels[f"enc_raw_{j}"].buf.last()
                if math.isnan(v):
                    return "闭环启动失败：J16/J17 无数据"
        if self._cl_mode in ("position", "c1_position") and self.wrist_calib is None:
            # 防御：正常情况下 `_default_wrist_calib()` 保证不为 None
            # （k 幅值=结构常数、符号=−trim方向）。这里只兜住人为清空的路径。
            return (
                "位置模式缺少 k/R 换算参数：标定对象被清空 → "
                "点「📥 重载标定（可选）」或重启上位机恢复内建默认"
            )
        if self._cl_mode in FORCE_MODES:
            last = self._tension_last
            if last is None or not 0 <= time.perf_counter() - last[0] <= STALE_MS / 1000:
                return "力控启动失败：无新鲜张力数据（先在观测台连接张力串口）"
        fb = feedback if feedback is not None else self._capture_feedback()
        limits = self._tension_limits()
        if limits is None:
            return "张力阈值非法，需 0 ≤ 下限 < 张力上限 < 直停上限 ≤ 200 N"
        if (
            fb.tension is not None
            and 0 <= fb.now - fb.tension[0] <= STALE_MS / 1000
            and limits.exceeded(fb.tension[1])
        ):
            return f"当前张力过载，超过直停上限 {limits.stop:g} N，禁止启动"
        if self._cl_mode != "position":
            issue = fb.pose_error() or fb.tension_error()
            if issue:
                return issue
            # 未设置的轴将在起环时按本帧自动归零。
            pose = tuple(
                0.0
                if self.angle_baseline[j] is None
                else self._angle_delta(self._axis_deg(j, sample[2]), self.angle_baseline[j])
                for j, sample in zip(WRIST_ENCODERS, fb.encoder)
            )
            if self._cl_mode != "tension":
                geo, issue = self._force_geometry(*pose)
                if issue:
                    return issue
            if self._cl_mode in TORQUE_MODES:
                params = self._force_params_v2(*pose)
                if params is None or (
                    self._cl_mode == "impedance" and self._impedance_params(*pose) is None
                ):
                    return "力控启动失败：力矩或阻抗参数非法"
                working = self._effective_flimits()[1]
                window = preload_window(
                    params.r_m, params.null_dir, 0.0, 0.0, params.f_min, working
                )
                if window is None or params.preload_n > window[1]:
                    return (
                        f"当前姿态预紧无解，预紧下限 {params.preload_n:g} N，"
                        f"逐缆张力范围 [{params.f_min:g}, {working:g}] N"
                    )
            elif self._cl_mode == "tight":
                params, issue = self._tight_params(*pose)
                if params is None:
                    return f"张紧启动失败：力控参数非法。{issue}"
            elif self._cl_mode == "tension" and self._tension_params() is None:
                return "力控启动失败：张力参数非法"
        if self._cl_mode == "c1_position":
            params = self._read_c1_position_params()
            if params is None:
                return "混合模式：专用参数无效，请检查目标、增益和限幅"
            _, _, reason = self._c1_position_feedback(self._force_fmax(), params.return_cable)
            if reason is not None:
                return f"混合模式：{reason}"
            if pose is not None:
                geo = self._c1_position_geometry(*pose, params.return_cable)
                if geo is None:
                    return "混合模式：姿态无效或两根角度绳无法独立控制双轴"
                result = hybrid_solve.solve(
                    geo.r_m,
                    params.c1.target_n,
                    params.c1.min_n,
                    params.c1.max_n,
                    return_cable=params.return_cable,
                )
                if result is None or not result.feasible:
                    return f"混合模式：三缆静力无解 [{params.c1.min_n:g}, {params.c1.max_n:g}] N"
        motors = self._enabled_motors()
        if self._cl_mode == "c1_position" and not set(MOTOR_FOR_CABLE).issubset(motors):
            return "混合模式：C1、C2、C3 对应的电机都需勾选"
        if not motors:
            return "闭环启动失败：未勾选任何绳"
        # 固件按活动域执行 0xD3 批量帧。启动前先核对勾选的电机。
        missing = self._scope_missing(motors)
        if missing:
            return (
                f"⛔ 闭环启动失败：P4 活动域不含 {self._motor_list_text(missing)}"
                f"（批量目标会被固件按活动域收窄）——先停止，再重新「使能直控」重建活动域"
            )
        if self._cl_mode in ("force", "impedance", "tight") and set(motors) != set(MOTOR_FOR_CABLE):
            return "三缆分配需要同时启用 C1、C2、C3"
        reason = self._feedback_error(fb, motors)
        if reason:
            return reason
        if self._cl_mode != "position" and fb.tension_error():
            return fb.tension_error()
        if self._cl_mode in TORQUE_MODES and self._force_ff_gain() > 0:
            if min(fb.tension[1]) < self._effective_flimits()[0] or min(fb.tension[1]) <= 0:
                return "前馈启动前请检查张力零点和三缆预紧，张力应为正且不低于下限"
        if fb.tension is not None and 0 <= fb.now - fb.tension[0] <= STALE_MS / 1000:
            if any(math.isfinite(v) and v > limits.working for v in fb.tension[1]):
                return "当前张力超过工作上限，禁止启动"
        return None

    def _start_closed_loop(self) -> None:
        """检查启动条件，初始化本轮基准和控制器状态，再启动定时线程。"""
        initial = self._capture_feedback()
        reason = self._start_cl_gate_reason(initial)
        if reason:
            self._imp_auto_on = False
            self._reject("启动闭环", reason, recheck=self._start_cl_gate_reason)
            return
        self._ramp_timer.stop()
        self._ramp_state.clear()
        # 以当前角补齐缺失的基准，保留已恢复的零位。
        if self._auto_zero_baselines():
            self._save_layout()
        if self._cl_mode in ("position", "c1_position"):
            for m, (_, v) in zip(SERVO_TARGETS, initial.motor):
                if v is not None and not math.isnan(v):
                    self._motor_origin[m] = int(v)
                    self.targets[m] = int(v)
            if self._cl_mode == "c1_position":
                pose = self._wrist_pose_now()
                if pose is not None:
                    for key, value in zip(("roll_tgt", "pitch_tgt"), pose):
                        edit = self._c1_position_edits[key]
                        if not edit.text().strip():
                            edit.setText(f"{value:.2f}")
                self._c1_position_state.reset()
                self._c1_angle_state.reset()
                self._c1_diag_rows.clear()
            else:
                for key, default in (
                    ("kp", 0.2),
                    ("ki", 0.05),
                    ("kd", 0.05),
                    ("k_ff", 0.3),
                    ("deadband", 0.3),
                    ("limit", 25.0),
                    ("max_step_f", 20.0),
                ):
                    e = self.cl_edits.get(key)
                    if e is not None and not e.text().strip():
                        e.setText(f"{default:g}")
                self._pos_pid_state.reset()
        if self._cl_mode in FORCE_MODES:
            # 位置基准 = 电机实测当前位置（不是上次指令）；按缆序映射
            # （与 _apply_force_step 同序，MOTOR_FOR_CABLE 换序时基准跟着换）。
            # 旧实现取 targets（上次指令），但力控下发不写 targets，重启会把
            # 基准退回力控前的旧目标 → 第一拍目标跳变（trim 被整段丢掉）。
            self._force_base = [int(v) for _, v in initial.motor]
            self._force_state.reset()
            self._tension_state.reset()
            self._force_trim = [0.0, 0.0, 0.0]
            self._tau_trim = [0.0, 0.0]  # 力矩修正积分：每轮从零起
            # 阻抗 D 项：角速度基准与滤波状态每轮清零（否则首拍会拿上一轮残留
            # 的角度算出一个巨大速度 → D 给反方向尖峰）
            self._imp_rate.reset()
            self._imp_omega = (0.0, 0.0)
            self._imp_d_tau = (0.0, 0.0)
            self._auto_t0_pc = None  # 自动调参：每轮从第 1 档起
            self._auto_stage = -1
            self._auto_kind = ""
            self._force_need_send = True  # 首拍把 base+0 发下去，先按住当前位置
            # 首拍取启动位姿。增量式位置目标需要逐拍更新参考，避免重复施加同一偏移。
            self._ff_len_ref = self._wrist_length_now()
            self._geo_rate.reset()
            self._diag_rate.reset()
        # 本轮闭环实际驱动的电机快照（运行中改勾选会先停闭环，见 _on_cable_enable_toggled）
        motors = self._enabled_motors()
        self._cl_motor_on = frozenset(motors)
        self._cl_active_mask = initial.status.get("active_motor_mask")
        self._generation_guard = GenerationGuard()
        self._generation_guard.check(initial.status, initial.now)
        self._gain_pending = False
        self._motion_epoch = getattr(self.rx_thread, "motion_epoch", 0)
        self._last_ticket = None
        self._entry_ticket = None
        self._last_tick_at = time.monotonic()
        self._publish_limits()
        with self._stop_lock:
            if self._lease_blocked or self._stop_pending:
                return
            self._cl_stop_request = None
            self.cl_enabled = True
        self._position_warning = False
        self._show_position_warning(self._capture_feedback().tension_error() is not None)
        self.cl_return_cable_combo.setEnabled(False)
        self.cl_btn.setText("■ 停止闭环")
        self.cl_btn.setStyleSheet(
            f"font-weight: bold; padding: 6px; color: white; background-color: {AT.T('good')};"
        )
        self._refresh_motor_rows()  # 点动/输入框/Go 按勾选×使能×闭环统一收口
        # 起点可能刚被刷新 → 参数缓存（含 origin）必须立刻失效，否则首拍仍用旧起点，
        # 会先朝旧位置走几拍（≤5 拍 × max_step）再被拉回来。
        self._cl_param_cache = None
        old = self._cl_loop
        if old is not None and old.isRunning():
            old.stop()
            old.wait(500)
        self._cl_loop = workers._ClLoopThread(self, CL_LOOP_PERIOD_S)
        # 先把参数快照生成好（GUI 线程），再放工作线程跑，避免首拍拿不到参数
        self._refresh_cl_param_cache()
        self._cl_hz = 0.0
        self._cl_beat = 0
        self._cl_dt_hist = deque(maxlen=100)
        self._cl_tick_ts = None  # 首拍 dt 用默认 0.01
        if self._cl_mode != "c1_position":
            self._diag_rows.clear()
            self._pos_diag_rows.clear()
        self._apply_run_prio()  # 跑环即降档：主图 3:1、表格/观测台 15Hz
        self._cl_tick_count = 0  # 每轮从零起（diag 抽样相位、状态行刷新都靠它）
        self._lock_lead_settings(True)
        for edit in self._limit_edits:
            edit.setReadOnly(True)
        self._start_experiment(initial)
        if settings.DIRECT_LOG_ON:
            self._direct_log_open()
            if getattr(self, "_direct_log_fp", None) is not None:
                self._direct_log_timer.start(20)
        # 启动检查全部通过后再开专用测试表，混合模式也必须在每次重启时重新建表。
        if self._sine_test_selected():
            self._sine_t0 = self._sine_t0_pc = self._auto_t0_pc = None
            self._auto_stage = -1
            self._auto_kind = ""
            if self._cl_mode == "c1_position" and self.cl_c1_auto_check.isChecked():
                self._auto_round = 0
            self._sine_log_open()
        self._cl_loop.start()
        if self._cl_mode == "force":
            mode = "力矩控制"
        elif self._cl_mode == "impedance":
            mode = "阻抗控制"
        elif self._cl_mode == "tension":
            mode = "张力控制"
        elif self._cl_mode == "tight":
            mode = "张紧控制"
        elif self._cl_mode == "c1_position":
            mode = f"C{self._hybrid_return_index + 1} 张力 + ROLL/PITCH 角度"
        else:
            # 位置模式只有一种结构：PID+前馈（绳长前馈 + PI，每拍限幅）
            mode = "位置·" + self._pos_loop_name()
        off = [m for m in SERVO_TARGETS if m not in self._cl_motor_on]
        scope_note = f"，驱动 {self._motor_list_text(motors)}"
        if off:
            scope_note += f"，未勾选 {self._motor_list_text(off)} 不下发"
            if self._cl_mode == "position":
                scope_note += "（缺绳纠偏不全，盯紧软限位）"
        if self._cl_mode == "position":
            kp_now = self._cl_fval("kp", 0.3, 0.0, 5.0)
            k_ff_now = self._cl_fval("k_ff", 0.3, 0.0, 1.0) if self.cl_ff_check.isChecked() else 0.0
            scope_note += f"，位置比例与前馈系数之和 {k_ff_now + kp_now:.2f}"
        self._ctrl_status(f"闭环运行（{mode}{scope_note}）。修改目标会立即生效。")
        if self._cl_mode == "c1_position" and self._c1_position_params is not None:
            _fmn = self._c1_position_params.c1.min_n
            _fmx = self._c1_position_params.c1.max_n
        else:
            _fmn, _fmx, _ = self._effective_flimits()
        # 记录本轮起点，便于核对累计行程。
        _log = dict(
            mode=self._cl_mode,
            motors=list(motors),
            origins={m: self._motor_origin.get(m) for m in SERVO_TARGETS},
            fmin=_fmn,
            fmax=_fmx,
            stop_n=self._force_fmax(),
        )
        if self._experiment is not None:
            _log["experiment"] = self._experiment.path.name
        if self._cl_mode == "position":
            _log["pos_loop"] = "pid_incr"
        self._safety("CL_START", **_log)
        self._check_cmd_authority()

    def _block_lease(self):
        """反馈失效时禁止陈旧目标、自动使能和普通续租。人工急停仍可用。"""
        self._lease_blocked = True
        self.armed = self._enabling = False
        self._direct_log_timer.stop()
        self._direct_log_close()
        self._want_closed_loop = self._want_goto_zero = False
        self._pending_target = None
        self._ramp_state.clear()
        self._ramp_timer.stop()
        self._enable_delay.stop()
        self._admit_timer.stop()
        self._zero_timer.stop()
        self._release_plan = None
        self.targets = dict.fromkeys(SERVO_TARGETS)
        rx = self.rx_thread
        if rx is not None:
            rx.block_normal = True
            if hasattr(rx, "drop_pending_tx"):
                rx.drop_pending_tx()
        self._set_arm_light()

    def _send_hold_now(self) -> bool:
        """丢弃待发运动帧，优先发送当前实测位置的保持帧。可能仍有力矩。"""
        if self.rx_thread is None or self._lease_blocked:
            return False
        fb = self._capture_feedback()
        if fb.motor_error(self._cl_motor_on, self._cl_active_mask):
            return False
        base = list(map(int, fb.abs_all[:P4_MOTOR_COUNT]))
        for m in SERVO_TARGETS:
            if fb.status["active_motor_mask"] & (1 << m):
                base[m] = int(fb.motor[m - 27][1])
        drop = getattr(self.rx_thread, "drop_pending_tx", None)
        if callable(drop):
            drop()  # 丢掉队列里尚未写出的运动指令，别让它们抢先跑
        frame = build_motor_pos_abs_cmd(base)
        if hasattr(self.rx_thread, "send_hold"):
            deadline = min(
                fb.status_at + P4_MAX_S,
                min(
                    ts
                    for m, (ts, _) in enumerate(fb.motor, 27)
                    if fb.status["active_motor_mask"] & (1 << m)
                )
                + POSE_MAX_S,
            )
            ok = self.rx_thread.send_hold(frame, deadline)
        else:
            try:
                ok = self.rx_thread.send(frame, priority=True)
            except TypeError:
                ok = self.rx_thread.send(frame)
        if ok:
            for m in SERVO_TARGETS:
                self.targets[m] = base[m]
            self._ui_call(self._safety, "CL_HOLD", targets={m: base[m] for m in SERVO_TARGETS})
        return bool(ok)

    def _stop_closed_loop_now(self, reason: str, *, hold: bool = True, popup: bool = True) -> None:
        """GUI 线程结束本轮闭环。急停或断开时不再发保持帧。"""
        with self._stop_lock:
            pending = self._pending_hold
            self._pending_hold = None
            if hold and pending is not None:
                reason, queued = pending
            else:
                queued = None
                self._invalidate_motion()
            self._cl_stop_request = reason or "停止"
        self._c1_cmd_tgt = None
        self._pose_command = None
        loop = self._cl_loop
        if loop is not None:
            loop.stop()
        if hold and self.cl_enabled and not self._lease_blocked:
            if not (self._send_hold_now() if queued is None else queued):
                self._block_lease()
                reason += "；无法确认当前位置，已停止续租，P4 保持未确认"
        if loop is not None:
            if not loop.wait(500):
                self._ctrl_status("控制线程尚未退出，禁止重新启动", log=False)
            else:
                self._cl_loop = None
        self._finish_experiment(reason)
        self._direct_log_timer.stop()
        self._direct_log_close()
        self._cl_timer.stop()
        self._imp_rate.reset()
        self._lock_lead_settings(False)
        for edit in self._limit_edits:
            edit.setReadOnly(False)
        self._imp_auto_on = False
        self._last_ticket = None
        fp = getattr(self, "_imp_log_fp", None)
        if fp is not None:
            fp.close()
            self._imp_log_fp = None
        self._sine_log_close()
        was_sweep = self.sweep_check.isChecked()
        self.sweep_check.setChecked(False)  # 停闭环同时停扫掠
        if was_sweep and self._cl_mode == "position":
            pose = self._wrist_pose_now()
            if pose is not None:
                key = self._sweep_key()
                self.cl_edits[key].setText(f"{pose[0] if key == 'roll_tgt' else pose[1]:+.2f}")
        self._force_recovery = False  # 恢复态随停环清除
        self._recovery_ok_since = None  # 计时器一并清防秒清
        if not self.cl_enabled:
            self._tighten_cl_active = False
            self._apply_run_prio()  # 已是停止态：确保回到全速档
            return
        was_tighten = self._tighten_cl_active and popup
        self._tighten_cl_active = False
        self.cl_enabled = False
        self._show_position_warning(False)
        self.cl_return_cable_combo.setEnabled(True)
        self._apply_run_prio()  # 停环恢复全速（主图 33FPS、表格 30Hz、观测台 20Hz）
        self._want_closed_loop = False
        self.cl_btn.setText("▶ 启动闭环")
        self.cl_btn.setStyleSheet("font-weight: bold; padding: 6px;")
        self._refresh_motor_rows()  # 输入框/Go/点动按勾选×使能恢复
        self._finalize_calib_rec()  # 闭环停止即收尾落盘（若在记录）
        self._cl_status_set(f"已停止（{reason}）")
        self._ctrl_status(f"闭环已停止：{reason}")
        self._safety("CL_STOP", reason=reason)
        if was_tighten:
            self._notify_cl_stop(reason)  # 记账完毕、状态已收敛，再弹窗

    def _stop_closed_loop(self, reason: str, *, hold: bool = True, popup: bool = True) -> None:
        """请求停止当前闭环。跨线程时先阻止新的目标，再由界面线程收尾。"""
        if self._in_gui_thread():
            self._stop_closed_loop_now(reason, hold=hold, popup=popup)
            return
        with self._stop_lock:
            if self._cl_stop_request is not None or not self.cl_enabled:
                return
            self._cl_stop_request = reason or "停止"
            self._invalidate_motion()
            if hold:
                try:
                    queued = self._send_hold_now()
                except Exception:
                    queued = False
                self._pending_hold = (reason, queued)
                if not queued and self.rx_thread is not None:
                    self.rx_thread.block_normal = True
                    if hasattr(self.rx_thread, "drop_pending_tx"):
                        self.rx_thread.drop_pending_tx()
            recording = self._experiment
            if recording is not None:
                recording.event("STOP_REQUEST", dict(reason=reason, hold=hold))
            self._ui_call(self._finish_worker_stop, self._cl_loop, reason, hold, popup)

    def _finish_worker_stop(self, loop, reason, hold, popup):
        if loop is self._cl_loop and self.cl_enabled and not self._stop_pending:
            self._stop_closed_loop_now(reason, hold=hold, popup=popup)

    def _invalidate_motion(self):
        if self.rx_thread is not None and hasattr(self.rx_thread, "cancel_motion"):
            self.rx_thread.cancel_motion()

    def _notify_cl_stop(self, reason: str) -> None:
        """一键紧绳会话的故障停环弹窗（复用 RejectDialog，动词=已停止）。

        日志/取证已由 _stop_closed_loop 完成（CL_STOP + 控制日志），这里只补
        弹窗、不写 GATE_REJECT；复查行复用紧绳门禁——故障清除（如张力回落
        fmax 内、腕回中行程内）后弹窗自动转 ✅可重试，什么时候能再按一目了然。"""
        dlg = self._reject_dlg
        if dlg is None:
            dlg = self._reject_dlg = RejectDialog(self)
        dlg.push(
            "🪢 一键紧绳",
            f"闭环异常停止：{reason}",
            recheck=lambda: self._tighten_gate_check()[0],
            verb="已停止",
        )

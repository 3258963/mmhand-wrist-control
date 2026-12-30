"""运动帧下发和张力控制器共用的输出限制。"""

from __future__ import annotations

import math
import threading
import time

from wrist.channels import MOTOR_FOR_CABLE
from wrist.control.feedforward import MAX_DT as FF_MAX_DT
from wrist.control.feedforward import coordinate_lead
from wrist.control.force import F_SENSOR_MIN_N, FORCE_OVERLOAD, FORCE_SENSOR_FAULT, STALE_MS
from wrist.feedback.snapshot import P4_MAX_S, POSE_MAX_S
from wrist.hardware.p4.generated_upper_protocol import MOTOR_COUNT as P4_MOTOR_COUNT
from wrist.hardware.p4.protocol import build_motor_pos_abs_cmd
from wrist.modes import TORQUE_MODES
from wrist.settings import CL_LOOP_PERIOD_S, MOTOR_SOFT_LIMIT, SERVO_TARGETS


class OutputMixin:
    def _cl_flag(self, key: str, widget) -> bool:
        """跑环标志读取（跨线程安全）：工作线程读快照，GUI 线程读控件。"""
        if not self._in_gui_thread():
            return bool(self._snapshot()[key])
        return bool(widget.isChecked())

    def _cl_status_set(self, txt: str) -> None:
        """闭环状态行写文字（跨线程安全）。"""
        hz = getattr(self, "_cl_hz", 0.0)
        if self.cl_enabled and self._cl_stop_request is None and hz:
            txt = f"{hz:.1f} Hz  " + txt
        self._ui_call(self.cl_status.setText, txt)

    def _in_gui_thread(self) -> bool:
        return threading.get_ident() == self._gui_thread_id

    def _ui_call(self, fn, *a, **kw) -> None:
        """在 GUI 线程执行 fn；若当前在工作线程则排队。"""
        if self._in_gui_thread():
            fn(*a, **kw)
        else:
            self._ui_queue.append((fn, a, kw))

    def _drain_ui_queue(self) -> None:
        """GUI 侧定时执行工作线程投递的 UI 动作（20 ms 一次）。"""
        q = self._ui_queue
        for _ in range(len(q)):
            try:
                fn, a, kw = q.popleft()
            except IndexError:
                break
            try:
                fn(*a, **kw)
            except Exception:  # 单个 UI 动作失败不应影响后续
                pass

    def _warn_batch_skip(self, reason: str) -> None:
        """批量下发被跳过时限频提示，避免静默不动（跨线程安全）。"""
        now = time.monotonic()
        if now - getattr(self, "_batch_warn_t", 0.0) < 1.0:
            return
        self._batch_warn_t = now
        self._ui_call(self._ctrl_status, f"批量下发跳过：{reason}", log=False)

    def _send_motor_batch(self, outs) -> bool:
        """将选中的腕部目标合成一帧 0xD3。成功表示已入发送队列，写出结果另查回执。"""
        if any(motor not in SERVO_TARGETS for motor in outs):
            self._warn_batch_skip("目标包含非腕部电机")
            return False
        if not outs or self.rx_thread is None or self._lease_blocked:
            return False
        fb = getattr(self._tick, "feedback", None)
        full = fb.abs_all if fb is not None else self.last_servo_abs_all
        if not full or len(full) < P4_MOTOR_COUNT:
            self._warn_batch_skip("无 30 路 ABS 快照")
            return False
        if self.rx_thread.tx_queue.qsize() > 200:
            self._warn_batch_skip("下行队列积压")
            return False
        base = [int(v) for v in full[:P4_MOTOR_COUNT]]
        for m in SERVO_TARGETS:
            v = self.targets.get(m) if fb is None or m in self._cl_motor_on else None
            if v is not None:
                base[m] = int(v)
        for m, out in outs.items():
            base[m] = int(out)
        frame = build_motor_pos_abs_cmd(base)
        if getattr(self._tick, "feedback", None) is not None:
            if self._cl_stop_request is not None or self._lease_blocked:
                return False
            deadline = min(
                fb.status_at + P4_MAX_S,
                min(ts for ts, *_ in fb.encoder) + POSE_MAX_S,
                min(fb.motor[m - 27][0] for m in self._cl_motor_on) + POSE_MAX_S,
            )
            if self._cl_mode != "position":
                if fb.tension is None:
                    return False
                deadline = min(deadline, fb.tension[0] + STALE_MS / 1000)
            if getattr(self._tick, "lead", None) and any(self._tick.lead.ff):
                deadline = min(
                    deadline,
                    min(fb.tension[0], *(x[0] for x in (*fb.motor, *fb.encoder))) + FF_MAX_DT,
                )
            if time.perf_counter() > deadline:
                return False
            if hasattr(self.rx_thread, "send_motion"):
                self._tick.ticket = self.rx_thread.send_motion(frame, self._motion_epoch, deadline)
                return self._tick.ticket is not None
        ok = self.rx_thread.send(frame)
        if not ok:
            self._warn_batch_skip("串口线程已停止")
        return ok

    def _travel_bounds(self, i, origin, max_trim):
        base = self._force_base[i]
        return (
            max(base - int(max_trim), origin - MOTOR_SOFT_LIMIT),
            min(base + int(max_trim), origin + MOTOR_SOFT_LIMIT),
        )

    def _coordinated_lead(self, model, p, pi, fb):
        lo, hi = [], []
        for i, motor in enumerate(MOTOR_FOR_CABLE):
            origin = self._motor_origin.get(motor)
            if origin is None or self._force_base is None:
                raise ValueError("缺少电机起点")
            a, b = self._travel_bounds(i, origin, p.max_trim)
            pos = self._motor_pos_now(motor)
            lo.append(a - pos)
            hi.append(b - pos)
        limits = p.max_step3 or (p.max_step,) * 3
        bounds = (fb.tension[1], p.f_min, self._effective_flimits()[1], p.trim_sign)
        result = coordinate_lead(
            model,
            CL_LOOP_PERIOD_S,
            self._tick.motion.velocity,
            p.ff_gain,
            pi,
            limits,
            lo,
            hi,
            tension_bounds=bounds,
        )
        self._tick.lead = result
        self._tick.travel_limited = tuple(
            not lo[i] <= pi[i] + result.requested[i] <= hi[i] or not lo[i] <= pi[i] <= hi[i]
            for i in range(3)
        )
        for i, allocated in enumerate(result.pi):
            # 只在 PI 自身被裁剪时阻止同向积分，不因几何缩放冻结纠偏。
            self._force_state.apply_travel_limit(i, pi[i] - allocated, p.trim_sign[i])
        self._force_state.ff_counts[:] = result.ff
        return result.step

    def _blocked_pull(self, i, delta, sign):
        """达到工作上限时只能保持或放绳，最终电机指令也要约束 PI 和前馈之和。"""
        sample = self._control_tension()
        if sample is None or sign * delta <= 0:
            return False
        limits = self._tension_limits()
        return limits is not None and sample[1][i] >= limits.working

    def _apply_force_step(self, step, max_trim: float) -> bool:
        """包括零步长在内，每台已启用电机都以本拍实测值重新生成目标。"""
        origins = [self._motor_origin.get(m) for m in MOTOR_FOR_CABLE]
        if any(o is None for o in origins) or self._force_base is None:
            self._stop_closed_loop("缺少电机起点")
            return False
        need_send = getattr(self, "_force_need_send", False)
        now_rel = self._control_plot_time()
        state = self._force_state if self._cl_mode in TORQUE_MODES else self._tension_state
        signs = self._force_trim_sign()
        if signs is None:
            self._stop_closed_loop("缆绳标定方向无效")
            return False
        outs = {}
        travel = list(getattr(self._tick, "travel_limited", (False,) * 3))
        for i, m in enumerate(MOTOR_FOR_CABLE):
            if m not in self._cl_motor_on:
                state.integ[i] = state.resid[i] = self._force_trim[i] = 0.0
                continue
            cur = self._motor_pos_now(m)
            lo, hi = self._travel_bounds(i, origins[i], max_trim)
            if not lo <= cur <= hi:
                self._stop_closed_loop(f"M{m} 实测位置超出允许行程")
                return False
            raw = cur + int(step[i])
            out = max(lo, min(hi, raw))
            travel[i] |= raw != out
            if need_send or self._blocked_pull(i, out - cur, signs[i]):
                out = cur
                state.resid[i] = 0.0
                if need_send or state.integ[i] > 0.0:
                    state.integ[i] = 0.0
                state.saturated[i] = True
            else:
                state.apply_travel_limit(i, raw - out, signs[i])
            if need_send or out != self.targets.get(m):
                outs[m] = out
        if outs and not self._send_motor_batch(outs):
            self._stop_closed_loop("张力环指令发送失败")
            return False
        if need_send:
            self._entry_ticket = getattr(self._tick, "ticket", None)
        self._force_need_send = False
        self._tick.travel_limited = tuple(travel)
        self.targets.update(outs)
        for i, m in enumerate(MOTOR_FOR_CABLE):
            if m in self._cl_motor_on:
                out = self.targets[m]
                self._force_trim[i] = float(out - self._force_base[i])
                self.channels[f"m{m}_tgt"].buf.append(now_rel, float(out))
                self.channels[f"force_trim_{i + 1}"].buf.append(now_rel, self._force_trim[i])
        return True

    def _force_tick_prelude(self, roll: float, pitch: float, name: str):
        """三力控模式共用的逐拍前置：越界停 / 张力丢失停。
        返回 (last|None)——None 时调用方直接 return（内部已处理提示）。"""
        # 直接张力模式不依赖力封闭分配，也要独立检查实测关节行程。
        if abs(roll) > 60.0 or pitch < -40.0 or pitch > 60.0:
            self._stop_closed_loop(f"{name}：关节越界 ROLL{roll:+.1f}° PITCH{pitch:+.1f}°")
            return None
        last = self._control_tension()
        if last is None:
            self._stop_closed_loop(f"{name}：张力数据丢失")
            return None
        return last

    def _force_tick_apply(
        self,
        name: str,
        p,
        trim,
        flags,
        last,
        roll: float,
        pitch: float,
        mode_id: int = 0,
        f_target=None,
    ):
        """检查张力计算标志、应用逐缆步长并更新显示。异常时请求停环。"""
        if flags & FORCE_OVERLOAD:
            self._trip_if_over(last, self._tension_limits())
            return False, None, 0
        if flags & FORCE_SENSOR_FAULT:
            self._stop_closed_loop(
                f"{name}：张力读数异常（物理不可能） ["
                + "/".join(f"{v:.1f}" for v in last[1])
                + f"] N，阈值 {F_SENSOR_MIN_N:g} N → 检查传感器接线/通道/零点"
            )
            return False, None, 0
        if trim is None:
            self._stop_closed_loop(f"{name}：张力读数失效")
            return False, None, 0
        tau = self._tau_meas(roll, pitch, last[1])  # 状态行用；曲线由样本入口统一推
        if f_target is not None:
            self._push_tension_tgt_curves(f_target)
        if not self._apply_force_step(trim, p.max_trim):
            return False, None, 0
        self._cl_tick_count = getattr(self, "_cl_tick_count", 0) + 1
        self._tick.force_targets = tuple(f_target) if f_target is not None else (None,) * 3
        self._record_diag(mode_id, roll, pitch, last[1], tau, p)
        return True, tau, self._cl_tick_count

    def _push_tension_tgt_curves(self, f_target) -> None:
        """把本拍三缆目标张力推到 `tension_f*_tgt` 曲线。

        只做曲线，不参与控制。与 `tension_f*`（实测）同组「腕部张力」，
        在曲线窗里可以三缆"目标 vs 实测"成对看。
        """
        try:
            vals = [float(v) for v in f_target][:3]
        except (TypeError, ValueError):
            return
        if len(vals) < 3:
            return
        rel = self._control_plot_time()
        for i, v in enumerate(vals, start=1):
            ch = self.channels.get(f"tension_f{i}_tgt")
            if ch is not None and math.isfinite(v):
                ch.buf.append(rel, v)

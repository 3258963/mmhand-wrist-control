"""直控准入、点动和斜坡。运动只发给已使能的腕部电机。"""

from __future__ import annotations

import math
import time

import wrist.recording.export as exports
import wrist.ui.theme as AT
from wrist.channels import MOTOR_FOR_CABLE, WRIST_ENCODERS
from wrist.control.coordinates import direct_delta
from wrist.control.force import STALE_MS
from wrist.feedback.snapshot import P4_MAX_S, POSE_MAX_S
from wrist.hardware.p4.generated_upper_protocol import MOTOR_COUNT as P4_MOTOR_COUNT
from wrist.hardware.p4.protocol import (
    SYSTEM_FAULT_OVERLOAD,
    SYSTEM_STATE_IDLE,
    SYSTEM_STATE_READY,
    SYSTEM_STATE_RECOVERY_REQUIRED,
    SYSTEM_STATE_RUN_DIRECT,
    SYSTEM_STATE_UNCONTROLLABLE,
    build_active_scope_cmd,
    build_motor_pos_abs_cmd,
    build_reset_cmd,
    build_servo_reset_zero_cmd,
    build_start_cmd,
    build_stop_cmd,
)
from wrist.settings import MOTOR_SOFT_LIMIT, SERVO_TARGETS
from wrist.ui.status import DIRECT_REJECT_NAMES


class DirectMixin:
    def _cable_label(self, motor: int) -> str:
        """电机号 → 缆名（MOTOR_FOR_CABLE 换序时标签跟着换）；不在缆序表返回空。"""
        try:
            return f"C{MOTOR_FOR_CABLE.index(motor) + 1}"
        except ValueError:
            return ""

    def _motor_enabled(self, motor: int) -> bool:
        """非腕部电机一律拒绝。旧布局中缺少复选框时，沿用腕部默认启用设置。"""
        if motor not in SERVO_TARGETS:
            return False
        cb = self.cable_enable_checks.get(motor)
        return True if cb is None else cb.isChecked()

    def _enabled_motors(self) -> list[int]:
        return [m for m in SERVO_TARGETS if self._motor_enabled(m)]

    def _enabled_motor_mask(self) -> int:
        return sum(1 << m for m in self._enabled_motors())

    def _motor_list_text(self, motors) -> str:
        return " ".join(f"M{m}·{c}" if (c := self._cable_label(m)) else f"M{m}" for m in motors)

    def _refresh_motor_rows(self) -> None:
        """按 勾选×使能×闭环 三态刷新 M27-29 行的点动/输入框/Go 可用性。"""
        for m in SERVO_TARGETS:
            on = self._motor_enabled(m)
            for b in self.jog_buttons_by_motor.get(m, ()):
                b.setEnabled(self.armed and on and not self.cl_enabled)
            if m in self.target_edits:
                self.target_edits[m].setEnabled(on and not self.cl_enabled)
            go = self.go_buttons.get(m)
            if go is not None:
                go.setEnabled(on and not self.cl_enabled)

    def _on_cable_enable_toggled(self, motor: int, checked: bool) -> None:
        cable = self._cable_label(motor)
        name = f"M{motor}" + (f"（{cable}）" if cable else "")
        if self.cl_enabled:
            # 闭环运行中改使能范围 = 改变控制结构：与切控制模式同款，先停再改。
            self._stop_closed_loop("使能范围变更", popup=False)
        if (
            self.armed
            or self._admit_timer.isActive()
            or self._enable_delay.isActive()
            or self._zero_timer.isActive()
        ):
            # 固件活动域在使能时确定。更换勾选后先停止，再重新申请活动域。
            self._on_stop()
            self._ctrl_status(
                f"M{motor} 勾选变更：已解除武装，请重新使能（P4 活动域按新勾选重建）", log=False
            )
        if not checked:
            self._ramp_state.pop(motor, None)  # 进行中的斜坡分步目标一并作废
        self._refresh_motor_rows()
        self._update_motor_info(motor)
        if checked:
            self._ctrl_status(f"☑ {name} 已勾选：使能/点动/闭环将包含它")
        else:
            self._ctrl_status(f"☐ {name} 已取消：不下发任何命令；重新使能后活动域不含它")
        self._save_layout()

    def _enable_tension_reason(self):
        if self._stop_pending:
            return "正在处理急停，请等待停机收尾"
        if self._protect_trip is None and not self._want_closed_loop:
            return None
        limits = self._tension_limits()
        if limits is None:
            return "张力上下限非法，禁止使能"
        if self._protect_trip is not None:
            fb = self._capture_feedback()
            if fb.tension_error() or fb.tension[0] <= self._estop_at:
                return "直停后请先确认三缆张力反馈有效并已更新"
            ceiling = min(limits.working, self._protect_trip.working)
            if max(fb.tension[1]) > ceiling:
                return f"直停后仍超张力上限 {ceiling:g} N，请检查残余张力"
        sample = self._tension_last
        if sample and 0 <= time.perf_counter() - sample[0] <= STALE_MS / 1000:
            if limits.exceeded(sample[1]):
                return "张力超过直停上限，禁止使能"
        return None

    def _enable_gate_check(self):
        """使能直控门禁（纯读，供按钮与拒绝弹窗 1Hz 复查共用）。

        返回 (reason|None, clear_pending)。clear_pending=True 对应
        「未勾选任何绳」：拒绝时需清预埋意图（防稍后补勾选时突然回零/起环）。
        多圈未知不算拒绝（走自动归零分支），不在此列。"""
        if not self.connected:
            return "未连接", False
        reason = self._enable_tension_reason()
        if reason:
            return reason, True
        motors = self._enabled_motors()
        if not motors:
            return "⛔ 未勾选任何绳：先在右侧 M27-M29 行勾选要使能的绳", True
        online = self.status_info.get("servo_online", 0)
        missing = [m for m in motors if not online >> m & 1]
        if missing:
            return f"{self._motor_list_text(missing)} 离线，检查供电/接线", False
        if self.route_info.get("scan_state") == 1:
            return "舵机路由全扫中，稍候再试", False
        if not self.last_servo_abs_all:
            return "等待 ABS 快照…", False
        return None, False

    def _p4_overload_reason(self) -> str:
        if not (self.status_info.get("faults", 0) & SYSTEM_FAULT_OVERLOAD or self._overload_motors):
            return ""
        motors = "、".join(
            f"M{m}" if load is None else f"M{m}({load:+d})"
            for m, load in self._overload_motors.items()
        )
        return f"P4 舵机过载{(' ' + motors) if motors else ''}，检查负载后重新使能"

    def _cancel_direct_motion(self, reason: str, *, discard_tx: bool = True) -> None:
        self.armed = self._enabling = False
        self._stop_closed_loop(reason, hold=False, popup=False)
        self._ramp_timer.stop()
        self._ramp_state.clear()
        self._release_plan = None
        self._enable_delay.stop()
        self._admit_timer.stop()
        self._zero_timer.stop()
        self._want_closed_loop = self._want_goto_zero = False
        self._pending_target = None
        self.targets = dict.fromkeys(SERVO_TARGETS)
        drop = getattr(self.rx_thread, "drop_pending_tx", None)
        if discard_tx and drop:
            drop()

    def _handle_p4_status(self, previous_overload: str) -> None:
        reason = self._p4_overload_reason()
        lost_control = self.armed and self.status_info.get("state") == SYSTEM_STATE_UNCONTROLLABLE
        enabling = (
            self._admit_timer.isActive()
            or self._enable_delay.isActive()
            or self._zero_timer.isActive()
        )
        if lost_control or (reason and (self.armed or (enabling and not previous_overload))):
            reason = reason or f"P4 不可控，故障位 0x{self.status_info.get('faults', 0):X}"
            self._cancel_direct_motion(reason)
        elif reason == previous_overload:
            return
        self._set_arm_light()
        if reason:
            self._ctrl_status(reason)
            self._safety("P4_FAULT", reason=reason, **self.status_info)

    def _on_enable_direct(self) -> None:
        # Go / 回零 / 启动闭环都可请求自动使能。保护停机后只能由显式使能恢复。
        overload = self._p4_overload_reason()
        if (overload or self._lease_blocked or self._protect_trip is not None) and (
            self._pending_target is not None or self._want_closed_loop or self._want_goto_zero
        ):
            self._pending_target = None
            self._want_closed_loop = self._want_goto_zero = False
            self._reject("使能直控", overload or "保护已锁定，请检查设备并手动重新使能")
            return
        reason, clear_pending = self._enable_gate_check()
        if reason:
            if clear_pending:
                # 拒绝时清预埋意图，防止稍后补勾使能时突然回零/起闭环
                self._want_closed_loop = False
                self._want_goto_zero = False
                self._pending_target = None
            self._reject("使能直控", reason, recheck=lambda: self._enable_gate_check()[0])
            return
        if self._lease_blocked:
            if self.rx_thread is None or self.rx_thread.stop_event.is_set():
                self._ctrl_status("串口线程不可用，请重新连接")
                return
            fb = self._capture_feedback()
            if not 0 <= fb.now - fb.status_at <= P4_MAX_S or any(
                not math.isfinite(v) or not 0 <= fb.now - ts <= POSE_MAX_S for ts, v in fb.motor
            ):
                self._ctrl_status("重新使能失败：等待有效 P4 状态及电机反馈")
                return
            with self._stop_lock:
                if self._stop_pending:
                    return
                self._lease_blocked = False
                self.rx_thread.block_normal = False
        motors = self._enabled_motors()
        mask = self._enabled_motor_mask()
        unknown = self.status_info.get("multiturn_unknown", 0) & mask
        if unknown:
            self._ctrl_status(f"多圈未知 → 正在归零 {self._motor_list_text(motors)}…")
            if self._send_bytes(build_servo_reset_zero_cmd(mask)):
                self._zero_poll_count = 0
                self._zero_timer.start(300)
            return
        self._finish_enable()

    def _on_reset(self) -> None:
        if not self.connected:
            self._ctrl_status("未连接")
            return
        if self._lease_blocked:
            self._ctrl_status("保护已锁定，请先检查设备并手动重新使能，复位不能解锁")
            return
        self._cancel_direct_motion("复位")
        if self._send_bytes(build_reset_cmd()):
            self.estop_latched = False
            self._set_arm_light()
            self._ctrl_status("已发送 RESET（清 E-STOP 锁存/可恢复故障，舵机断扭）")

    def _on_admit_poll(self) -> None:
        """使能后确认 P4 真正进入 RUN_DIRECT，否则显示拒绝原因。"""
        self._admit_poll += 1
        info = self.status_info
        # 到位后固件可释放 owner；保护停机也会保留 direct 模式位。
        applied = info.get("applied_generation")
        new_command = applied is None or (
            applied == info.get("pending_generation") and applied != self._prior_applied_generation
        )
        direct_state = info.get("state") in (
            SYSTEM_STATE_RUN_DIRECT,
            SYSTEM_STATE_IDLE,
            SYSTEM_STATE_READY,
            SYSTEM_STATE_RECOVERY_REQUIRED,
        )
        if (
            self._status_rx_at > self._admit_sent_at
            and new_command
            and direct_state
            and info.get("control_mode") == 1
            and not info.get("direct_reject")
            and not self._p4_overload_reason()
        ):
            # 使能确认前先核对活动域：0xD3 批量帧按它收窄，若只含部分电机，
            # 一键紧绳/松绳/力控会"只有一台动"。不符就重写一次活动域再等。
            missing = self._scope_missing(self._enabled_motors())
            if missing and getattr(self, "_scope_retry", 0) < 2:
                self._scope_retry = getattr(self, "_scope_retry", 0) + 1
                self._ctrl_status(
                    f"⚠ 活动域缺少 {self._motor_list_text(missing)}："
                    f"正在重写活动域（第 {self._scope_retry} 次）"
                )
                self._send_bytes(build_stop_cmd())
                self._send_bytes(build_reset_cmd())
                self._send_bytes(build_active_scope_cmd(self._enabled_motor_mask(), 0, False))
                self._admit_timer.stop()
                self._enable_delay.start(150)
                return
            if missing:
                self._cancel_direct_motion("使能活动域不完整")
                self._reject("使能直控", f"P4 活动域仍缺少 {self._motor_list_text(missing)}")
                return
            self._scope_retry = 0
            self._admit_timer.stop()
            if self._lease_blocked:
                return
            reason = self._enable_tension_reason()
            if reason:
                self._request_estop(reason)
                return
            with self._stop_lock:
                if self._lease_blocked:
                    return
                self.armed = True
                self._enabling = False
                self._protect_trip = None
                self.estop_latched = False
            self._set_arm_light()
            auto_zeroed = self._auto_zero_baselines()
            if auto_zeroed:
                self._save_layout()
            for m in SERVO_TARGETS:
                v = self.channels[f"m{m}_abs"].buf.last()
                self.targets[m] = int(v) if math.isfinite(v) else None
                self._update_motor_info(m)
            self._record_motor_origins()
            if self._want_closed_loop:
                self._want_closed_loop = False
                self._start_closed_loop()
            if getattr(self, "_want_goto_zero", False):
                self._want_goto_zero = False
                data = exports.load_named_json("wrist_zero.json")
                if data and "motors" in data:
                    self._do_goto_zero(data)
            if self._pending_target is not None:
                motor, rel = self._pending_target
                self._pending_target = None
                base = self.targets.get(motor)
                if base is None:
                    self._ctrl_status(f"M{motor} 缺少实测位置，手动目标已取消")
                    return
                self._send_motor_target(motor, base + direct_delta(motor, rel, self._direct_sign))
                self._ctrl_status(f"自动使能完成，M{motor} 相对 {rel:+d} → 绝对 {base + rel:+d}")
            motors = self._enabled_motors()
            off = [m for m in SERVO_TARGETS if m not in motors]
            self._ctrl_status(
                f"✅ RUN_DIRECT 已确认（使能 {self._motor_list_text(motors)}"
                + (f"；未勾选 {self._motor_list_text(off)} 不下发）" if off else "）")
                + "：小步长点动测方向"
            )
            return
        if self._admit_poll >= 12:
            self._enabling = False
            if self._protect_trip is not None:
                self._block_lease()
            self._admit_timer.stop()
            self._want_closed_loop = self._want_goto_zero = False
            self._pending_target = None
            reason = info.get("direct_reject", 0)
            state = info.get("state")
            if self._p4_overload_reason():
                self._reject("使能直控", self._p4_overload_reason())
            elif state == 0 and self.estop_latched:
                self._reject("使能直控", "⛔ 使能被拒，请检查急停状态和设备反馈")
            else:
                self._reject(
                    "使能直控",
                    f"⛔ 使能未确认 state={state} reject={DIRECT_REJECT_NAMES.get(reason, reason)}",
                )
            return
        self._ctrl_status(f"等待 RUN_DIRECT 确认 {self._admit_poll * 0.2:.1f}s…")

    def _on_zero_poll(self) -> None:
        self._zero_poll_count += 1
        unknown = self.status_info.get("multiturn_unknown", 0) & self._enabled_motor_mask()
        if unknown == 0:
            self._zero_timer.stop()
            self._ctrl_status("归零完成")
            self._finish_enable()
            return
        if self._zero_poll_count >= 20:
            self._zero_timer.stop()
            self._ctrl_status("归零超时（6s），多圈仍未知；检查舵机在线后重试")
        else:
            self._ctrl_status(f"等待归零 {self._zero_poll_count * 0.3:.1f}s…")

    def _scope_missing(self, motors) -> list[int]:
        """返回不在 P4 当前活动域里的电机（活动域=0/未知时返回空，视为未知）。

        0xD3 批量帧在固件里是 `active_motor_mask & validMotorChannelMask()`，
        上位机先检查所选电机，避免批量目标只有部分生效。
        """
        active = int(self.status_info.get("active_motor_mask", 0) or 0)
        if active == 0:
            return []  # 还没收到状态帧：不做判断
        return [m for m in motors if not (active >> m & 1)]

    def _finish_enable(self) -> None:
        mask = self._enabled_motor_mask()
        if not mask:
            self._ctrl_status("⛔ 未勾选任何绳：先在右侧 M27-M29 行勾选要使能的绳")
            return
        if self.armed:
            self._cancel_direct_motion("重新使能")
            self._set_arm_light()
        self._scope_retry = 0
        self._admit_timer.stop()
        self._enable_mask = mask
        if not self._send_bytes(build_stop_cmd()) or not self._send_bytes(build_reset_cmd()):
            self._ctrl_status("使能失败：STOP 或 RESET 未入队")
            return
        self.estop_latched = False
        # 活动域只含勾选的绳：固件就绪检查/离线故障/0xD3 命令都按此掩码收窄
        ok = self._send_bytes(build_active_scope_cmd(mask, 0, False))
        if not ok:
            self._ctrl_status("使能发送失败：活动域写入未被受理")
            return
        # 活动域要等状态机清空 owner 后才落地：给一拍时间再 START，否则会沿用旧掩码
        self._enable_delay.start(150)

    def _finish_enable_start(self) -> None:
        if (
            not self.connected
            or self.estop_latched
            or self._lease_blocked
            or self._enable_mask != self._enabled_motor_mask()
        ):
            return
        reason = self._enable_tension_reason()
        if reason:
            if self._protect_trip is not None:
                self._block_lease()
            self._reject("使能直控", reason)
            return
        fb = self._capture_feedback()
        if self._protect_trip is not None and (
            not 0 <= fb.now - fb.status_at <= P4_MAX_S
            or len(fb.abs_all) < P4_MOTOR_COUNT
            or not all(map(math.isfinite, fb.abs_all))
            or any(not 0 <= fb.now - ts <= POSE_MAX_S for ts, _ in fb.motor)
        ):
            self._block_lease()
            self._ctrl_status("直停后重新使能失败，等待有效 P4 状态和实测位置")
            return
        if not fb.abs_all:
            return
        self._enabling = True
        online = fb.status.get("servo_online", 0)
        targets = [v if online & (1 << i) else 0 for i, v in enumerate(fb.abs_all)]
        self._admit_sent_at = time.perf_counter()
        self._prior_applied_generation = self.status_info.get("applied_generation")
        ok = self._send_bytes(build_start_cmd())
        ok = self._send_bytes(build_motor_pos_abs_cmd(targets)) and ok
        if not ok:
            self._enabling = False
            if self._protect_trip is not None:
                self._block_lease()
            self._ctrl_status("使能发送失败")
            return
        self._admit_poll = 0
        self._admit_timer.start(200)

    def _set_arm_light(self) -> None:
        self._refresh_motor_rows()
        if not self.armed:
            self._pending_target = None
        if self.armed:
            self.arm_light.setText("● 已使能 直控中")
            self.arm_light.setStyleSheet(
                f"font-size: 13px; font-weight: bold; color: {AT.T('good')}; padding: 2px;"
            )
        elif self._p4_overload_reason():
            self.arm_light.setText("⛔ " + self._p4_overload_reason())
            self.arm_light.setStyleSheet(
                f"font-size: 13px; font-weight: bold; color: {AT.T('bad')}; padding: 2px;"
            )
        elif self.estop_latched:
            self.arm_light.setText("⛔ 已锁定，请检查后手动使能直控")
            self.arm_light.setStyleSheet(
                f"font-size: 13px; font-weight: bold; color: {AT.T('bad')}; padding: 2px;"
            )
        else:
            self.arm_light.setText("● 未使能（点「使能直控」后按钮才可用）")
            self.arm_light.setStyleSheet(
                f"font-size: 13px; font-weight: bold; color: {AT.T('warn')}; padding: 2px;"
            )

    def _record_motor_origins(self) -> None:
        for m in SERVO_TARGETS:
            v = self.channels[f"m{m}_abs"].buf.last()
            self._motor_origin[m] = None if math.isnan(v) else int(v)

    def _update_motor_info(self, motor: int) -> None:
        if motor not in getattr(self, "motor_info", {}):
            return
        cur = self.channels[f"m{motor}_abs"].buf.last()
        cur_txt = "--" if math.isnan(cur) else f"{int(cur):+d}"
        tgt = self.targets.get(motor)
        tgt_txt = "--" if tgt is None else f"{tgt:+d}"
        origin = self._motor_origin.get(motor)
        origin_txt = "--" if origin is None else f"{origin:+d}"
        off_txt = "--"
        if origin is not None and not math.isnan(cur):
            off_txt = f"{int(cur) - origin:+d}"
        ch_spd = self.channels.get(f"m{motor}_speed")
        spd = ch_spd.buf.last() if ch_spd is not None else None
        spd_txt = ""
        if spd is not None and not math.isnan(spd):
            spd_txt = f"  速度 {spd:+.0f}c/s"
        if not self._motor_enabled(motor):
            text = f"实际 {cur_txt}（☐ 未勾选，不下发命令）"
        elif self.armed:
            text = f"起点 {origin_txt}  实际 {cur_txt}  目标 {tgt_txt}  累计 {off_txt}{spd_txt}"
        else:
            text = f"实际 {cur_txt}（未使能）{spd_txt}"
        cache = getattr(self, "_motor_info_cache", None)
        if cache is None:
            cache = self._motor_info_cache = {}
        if cache.get(motor) != text:
            cache[motor] = text
            self.motor_info[motor].setText(text)

    def _soft_limit_base(self, motor: int) -> int:
        origin = self._motor_origin.get(motor)
        if origin is not None:
            return origin
        v = self.channels[f"m{motor}_abs"].buf.last()
        return 0 if math.isnan(v) else int(v)

    def _clamp_to_soft_limit(self, motor: int, tgt: int) -> int:
        base = self._soft_limit_base(motor)
        return max(base - MOTOR_SOFT_LIMIT, min(base + MOTOR_SOFT_LIMIT, tgt))

    def _motor_pos_now(self, motor: int) -> int:
        """闭环只能使用已经通过本拍门禁的 ABS 反馈。"""
        fb = getattr(self._tick, "feedback", None)
        if fb is None and getattr(self.rx_thread, "feedback", None) is not None:
            fb = self._capture_feedback()
        if fb is not None:
            return int(fb.motor[motor - 27][1])
        v = self.channels[f"m{motor}_abs"].buf.last()
        if v is None or not math.isfinite(v):
            raise ValueError(f"M{motor} 缺少实测位置")
        return int(v)

    def _send_motor_target(self, motor: int, tgt: int) -> None:
        """手动目标按面板选项立即发送或分步执行。未选中的绳不下发。"""
        if not self._motor_enabled(motor):  # 逐绳开关门禁：未勾选一律不下发
            self._reject(
                "直控目标",
                f"M{motor} 未勾选使能开关，跳过目标 {tgt:+d}",
                recheck=lambda: None if self._motor_enabled(motor) else f"M{motor} 未勾选使能开关",
            )
            return
        cur = self.targets.get(motor)
        start = cur if cur is not None else self._soft_limit_base(motor)
        if not self.ramp_check.isChecked():
            self._ramp_state.pop(motor, None)
            try:
                measured = {m: self._motor_pos_now(m) for m in self._enabled_motors()}
            except ValueError as exc:
                self._reject("直控目标", str(exc))
                return
            outs = measured.copy()
            for m in list(self._ramp_state):
                v = self.targets.get(m)
                if v is not None:
                    outs[m] = v
            outs[motor] = tgt
            self._send_direct_targets(
                outs,
                "DIRECT",
                motor=motor,
                target=tgt,
                delta=tgt - start,
                # 记下发送瞬间的实测，便于区分"发了没执行"还是"目标没变"
                meas=measured,
            )
            return
        self._ramp_state[motor] = {"target": tgt}
        if not self._ramp_timer.isActive():
            self._ramp_first_tick = True
            self._ramp_timer.start(50)

    def _send_direct_targets(self, outs: dict[int, int], why: str, **detail) -> bool:
        """直控只对已勾选的腕部电机更新目标，三缆合并为一帧 0xD3。"""
        clean = {int(m): int(v) for m, v in outs.items() if self._motor_enabled(m)}
        if not clean:
            return False
        if not self._send_motor_batch(clean):
            self._warn_batch_skip(f"{why}：批量下发失败")
            return False
        for m, out in clean.items():
            self.targets[m] = out
            rel = self._latest_t
            if rel is not None:
                ch = self.channels.get(f"m{m}_tgt")
                if ch is not None:
                    ch.buf.append(rel, float(out))
        self._safety(why, outs=clean, **detail)
        return True

    def _auto_zero_baselines(self) -> bool:
        """角度基准缺失时以当前角自动归零（已有基准不动），返回是否归零过。

        两处调用：使能确认、启动闭环。归零后由调用方决定是否立即落盘
        （使能处落盘防重启丢失；启动处也落盘）。
        """
        zeroed = False
        for j in WRIST_ENCODERS:
            if self.angle_baseline[j] is None:
                self._set_baseline_from_current(j)
                zeroed = True
        return zeroed

    def _on_ramp_tick(self) -> None:
        """每 50 ms 合并一帧直控斜坡目标。取消勾选即取消该电机的剩余步。"""
        step = max(1, int(self.ramp_rate_spin.value() * 0.05))
        outs = {}
        done = []
        for motor, st in list(self._ramp_state.items()):
            if not self._motor_enabled(motor):  # 中途取消勾选：剩余分步作废
                del self._ramp_state[motor]
                continue
            cur = self.targets.get(motor)
            pos = cur if cur is not None else self._soft_limit_base(motor)
            delta = st["target"] - pos
            move = max(-step, min(step, delta))
            nxt = pos + move
            outs[motor] = nxt
            if st["target"] == nxt:
                done.append(motor)
        if outs:
            if self._ramp_first_tick:
                # 批量帧也带其余绳：启动斜坡时按实测保持，之后沿用已发目标。
                try:
                    for m in self._enabled_motors():
                        if m not in outs:
                            outs[m] = self._motor_pos_now(m)
                except ValueError as exc:
                    self._ramp_state.clear()
                    self._ramp_timer.stop()
                    self._ctrl_status(f"斜坡已取消，{exc}")
                    return
                self._ramp_first_tick = False
            if not self._send_direct_targets(outs, "RAMP"):
                self._ramp_state.clear()
                self._ramp_timer.stop()
                return
            for motor in outs:
                self._update_motor_info(motor)
        for motor in done:
            self._ramp_state.pop(motor, None)
        if not self._ramp_state:
            self._ramp_timer.stop()

    def _relative_target_base(self, motor: int) -> int:
        if motor in self._ramp_state:
            return self._ramp_state[motor]["target"]
        sent = self.targets.get(motor)
        return sent if sent is not None else self._motor_pos_now(motor)

    def _jog(self, motor: int, delta: int) -> None:
        if self.cl_enabled:
            self._reject(
                "点动",
                "闭环运行中：先停止闭环再手动",
                recheck=lambda: "闭环运行中：先停止闭环再手动" if self.cl_enabled else None,
            )
            return
        if not self._motor_enabled(motor):
            self._reject(
                "点动",
                f"M{motor} 未勾选使能开关，点动被忽略",
                recheck=lambda: None if self._motor_enabled(motor) else f"M{motor} 未勾选使能开关",
            )
            return
        if not self.armed:
            self._reject(
                "点动",
                "先点上方「使能直控」",
                recheck=lambda: None if self.armed else "先点上方「使能直控」",
            )
            return
        real = direct_delta(motor, delta, self._direct_sign)
        try:
            tgt = self._relative_target_base(motor) + real
        except ValueError as exc:
            self._reject("点动", str(exc))
            return
        self._send_motor_target(motor, tgt)
        self._ctrl_status(f"M{motor} → {tgt:+d} (Δ{delta:+d})", log=False)

    def _send_manual_target(self, motor: int, edit) -> None:
        """输入语义：整数 N = 从【上次下发的目标】相对走 N。

        首次（还没下发过目标）用当前实测位置做基准。这样连按同一次序会累加，
        与 ± 点动的语义一致；否则第一次还没走完时，第二次按"实测位置"算出来的
        目标可能还是同一个，看起来"没反应"。
        """
        if self.cl_enabled:
            self._reject(
                "手动目标",
                "闭环运行中：先停止闭环再手动",
                recheck=lambda: "闭环运行中：先停止闭环再手动" if self.cl_enabled else None,
            )
            return
        text = edit.text().strip().replace("−", "-").replace("＋", "+")
        if not text:
            self._reject(
                "手动目标",
                f"M{motor}：请输入相对位移（基准=上次目标，首次=当前位置；如 500 或 -300）",
            )
            return
        if text.startswith("+"):
            text = text[1:]
        try:
            rel = int(text)
        except ValueError:
            self._reject("手动目标", f"M{motor}：无法识别 [{edit.text().strip()}]，只接受整数")
            return
        if not -MOTOR_SOFT_LIMIT <= rel <= MOTOR_SOFT_LIMIT:
            self._reject("手动目标", f"M{motor}：位移 {rel:+d} 超出软件输入范围")
            return
        if not self._motor_enabled(motor):
            self._reject(
                "手动目标",
                f"M{motor} 未勾选使能开关，目标被忽略",
                recheck=lambda: None if self._motor_enabled(motor) else f"M{motor} 未勾选使能开关",
            )
            return
        if not self.armed:
            # 未使能：暂存相对量，使能完成（记录起点）后再换算发送。
            self._pending_target = (motor, rel)
            self._ctrl_status(f"未使能 → 自动使能中，随后 M{motor} 相对 {rel:+d}")
            self._on_enable_direct()
            return
        try:
            base = self._relative_target_base(motor)
        except ValueError as exc:
            self._reject("手动目标", str(exc))
            return
        real = direct_delta(motor, rel, self._direct_sign)
        self._send_motor_target(motor, base + real)
        self._ctrl_status(f"M{motor} 基准 {base:+d} 相对 {rel:+d} → {base + real:+d}")

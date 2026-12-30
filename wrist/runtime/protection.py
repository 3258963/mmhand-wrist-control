"""急停、松绳、紧绳、零位保存和回零。"""

from __future__ import annotations

import math
import time

from PySide6.QtCore import QTimer

import wrist.recording.export as exports
from wrist.channels import MOTOR_FOR_CABLE, WRIST_ENCODERS
from wrist.control.coordinates import release_delta, tighten_t_use
from wrist.control.force import F_SENSOR_MIN_N, STALE_MS
from wrist.hardware.p4.protocol import build_stop_cmd
from wrist.recording.export import save_named_json
from wrist.settings import RELEASE_COUNTS, SERVO_TARGETS


class ProtectionMixin:
    def _save_wrist_zero(self) -> None:
        motors = {}
        for m in SERVO_TARGETS:
            v = self.channels[f"m{m}_abs"].buf.last()
            if math.isnan(v):
                self._ctrl_status("存储零位失败：M27-29 尚无位置数据")
                return
            motors[str(m)] = int(v)
        encs = {}
        for j in WRIST_ENCODERS:
            v = self.channels[f"enc_raw_{j}"].buf.last()
            if math.isnan(v):
                self._ctrl_status("存储零位失败：J16/J17 尚无数据")
                return
            encs[str(j)] = int(v)
        ok = save_named_json(
            "wrist_zero.json",
            {
                "motors": motors,
                "encoders": encs,
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            },
        )
        if ok:
            self._ctrl_status(f"💾 零位已存储 M={motors} J16/J17={encs['16']}/{encs['17']}")
        else:
            self._ctrl_status("存储零位失败：文件写入被拒")

    RELEASE_STEPS = 5  # 2500 counts 拆 5 步，每步 500c

    RELEASE_STEP_MS = 200

    def _release_gate_reason(self):
        """一键松绳门禁（纯读，供按钮与拒绝弹窗 1Hz 复查共用）。

        覆盖：使能/连接 / 非闭环 / 无在途计划 / trim_sign 合法 / ≥1 绳勾选 /
        P4 活动域 / 勾选在缆序映射内。不做张力检测。"""
        if not self.armed or not self.connected:
            return "一键松绳：未使能/未连接"
        if self.cl_enabled:
            return "一键松绳：闭环运行中，先停止闭环"
        if getattr(self, "_release_plan", None):
            return "一键松绳：上一次松绳还在执行，等它结束"
        sign = self._force_trim_sign()
        deltas = release_delta(sign) if sign else None
        if deltas is None:
            return "一键松绳：trim方向非法（需 3 个 ±1）"
        motors = [m for m in SERVO_TARGETS if self._motor_enabled(m)]
        if not motors:
            return "一键松绳：未勾选任何绳"
        # 松绳走 0xD3 批量帧 → 同样受固件活动域收窄；缺电机时先补活动域
        missing = self._scope_missing(motors)
        if missing:
            return (
                f"⛔ 一键松绳：P4 活动域不含 {self._motor_list_text(missing)}"
                f"——先停止并重新「使能直控」重建活动域后再松绳"
            )
        for m in motors:
            if self.targets.get(m) is None and not math.isfinite(
                self.channels[f"m{m}_abs"].buf.last()
            ):
                return f"一键松绳：M{m} 缺少实测位置"
        if not any(m in MOTOR_FOR_CABLE for m in motors):
            return "一键松绳：勾选的绳都不在 M27-29 映射内"
        return None

    def _on_release_rope(self) -> None:
        """按收绳的反方向分步放松。此动作不以新鲜张力作为启动条件。"""
        reason = self._release_gate_reason()
        if reason:
            self._reject("🪢 一键松绳", reason, recheck=self._release_gate_reason)
            return
        sign = self._force_trim_sign()
        deltas = release_delta(sign)
        motors = [m for m in SERVO_TARGETS if self._motor_enabled(m)]
        items = []
        skipped = []
        for i, m in enumerate(MOTOR_FOR_CABLE):
            if m not in motors:
                skipped.append(m)
                continue
            t = self.targets.get(m)
            baseline = t if t is not None else self._motor_pos_now(m)
            if t is None:
                # 未保存过目标时，从实测位置开始分步。
                self.targets[m] = baseline
            items.append(
                {
                    "motor": m,
                    "delta": int(deltas[i]),
                    "moved": 0,
                }
            )
        # 松绳前先取消这些电机的在途斜坡：否则 _on_ramp_tick 会继续朝旧目标走，
        # 把松绳目标顶回去（"点了松绳只有一根动"的常见原因之一）。
        for item in items:
            self._ramp_state.pop(item["motor"], None)
        if not self._ramp_state and self._ramp_timer.isActive():
            self._ramp_timer.stop()
        per_step = max(1, RELEASE_COUNTS // self.RELEASE_STEPS)
        self._release_plan = {
            "items": items,
            "per_step": per_step,
            "left": self.RELEASE_STEPS,
            "skipped": skipped,
            "sign": list(sign) if sign else None,
        }
        note = "" if not skipped else f"（未勾选跳过 {self._motor_list_text(skipped)}）"
        self._ctrl_status(
            f"🪢 一键松绳：M={[it['motor'] for it in items]}{note} 分 "
            f"{self.RELEASE_STEPS} 步 × {per_step}c（每台共 {per_step * self.RELEASE_STEPS}c）"
        )
        self._safety(
            "RELEASE_START",
            motors=[it["motor"] for it in items],
            per_step=per_step,
            total=per_step * self.RELEASE_STEPS,
            sign=sign,
            skipped=skipped,
        )
        self._release_step()

    def _release_step(self, expected_plan=None) -> None:
        """执行一步松绳（一帧 0xD3 批量；不看张力）。"""
        plan = getattr(self, "_release_plan", None)
        if not plan or (expected_plan is not None and plan is not expected_plan):
            return
        outs = {}
        for item in plan["items"]:
            m = item["motor"]
            step = plan["per_step"] * (1 if item["delta"] >= 0 else -1)
            cur = self.targets.get(m)
            if cur is None:
                # 急停会清空 targets：此时继续放没有基准，直接中止免得猜
                self._release_plan = None
                self._ctrl_status(f"⛔ 一键松绳中止：M{m} 没有指令基准（刚急停过？先重新使能）")
                self._safety("RELEASE_ABORT", reason="no_baseline", motor=m)
                return
            outs[m] = int(max(-30000, min(30000, cur + step)))
            item["_next_step"] = step
        if not self._send_direct_targets(outs, "RELEASE_STEP"):
            self._release_plan = None
            self._ctrl_status("⛔ 一键松绳中止：批量下发失败（无 ABS 快照/串口积压）")
            return
        for item in plan["items"]:
            item["moved"] += item.pop("_next_step", 0)

        plan["left"] -= 1
        self._safety(
            "RELEASE_STEP",
            left=plan["left"],
            moved={it["motor"]: it["moved"] for it in plan["items"]},
        )
        if plan["left"] <= 0:
            self._release_plan = None
            moved = {it["motor"]: it["moved"] for it in plan["items"]}
            self._ctrl_status(f"✅ 一键松绳完成：{moved}")
            self._safety("RELEASE_DONE", moved=moved)
            return
        QTimer.singleShot(self.RELEASE_STEP_MS, lambda: self._release_step(plan))

    def _tighten_gate_check(self):
        """一键紧绳门禁十三查（纯读，供按钮与拒绝弹窗 1Hz 复查共用）。

        返回 (reason|None, ctx)：通过时 ctx 携带事务所需值（t_use/t_tgt/
        n̂/f 界），handler 直接复用不重算；拒绝时 ctx 为空 dict。"""
        ctx = {}
        if not self.armed or not self.connected:
            return "一键紧绳：未使能/未连接", ctx
        if self.cl_enabled:
            return "一键紧绳：闭环运行中，先停止闭环", ctx
        last = self._tension_last
        if last is None or not 0 <= time.perf_counter() - last[0] <= STALE_MS / 1000:
            return "一键紧绳：无新鲜张力数据（先连观测台张力串口）", ctx
        # 切换模式前先排除反馈异常，避免启动后立即停环。
        _fmn, _fmx, _ok = self._effective_flimits()
        if not _ok or any(not math.isfinite(v) or v < F_SENSOR_MIN_N or v > _fmx for v in last[1]):
            return "一键紧绳：当前张力已过载/非法，先松绳再恢复", ctx
        unchecked = [m for m in SERVO_TARGETS if not self._motor_enabled(m)]
        if unchecked:
            return f"一键紧绳：需三缆全勾选（M{unchecked} 未勾）", ctx
        pose = self._wrist_pose_now()
        if pose is None:
            return "一键紧绳：无位姿（J16/J17 未归零或无数据）", ctx
        geo, issue = self._force_geometry(*pose)
        if issue:
            return f"一键紧绳：{issue}", ctx
        out_model, nd = geo
        fmin_eff, fmax_eff, ok = self._effective_flimits()
        if not ok:
            return "一键紧绳：阈值非法（需 fmin<fmax）", ctx
        t_min_req = fmin_eff / min(nd)
        t_max_allow = fmax_eff / max(nd)
        t_tgt_raw = self._cl_fval("preload", 5.0, 0.0, 200.0)
        if not (t_min_req <= t_tgt_raw <= t_max_allow):
            return (
                f"一键紧绳：t={t_tgt_raw:g}N 不在当前位姿可行域 "
                f"[{t_min_req:.2f},{t_max_allow:.2f}]N"
            ), ctx
        t_use, reason = tighten_t_use(
            t_tgt_raw,
            self._cl_fval("t_min", 0.0, 0.0, 200.0),
            self._cl_fval("t_max", 0.0, 0.0, 200.0),
            t_min_req,
            t_max_allow,
        )
        if t_use is None:
            return f"一键紧绳：{reason}", ctx
        if self._force_params_v2(pose[0], pose[1]) is None:
            return ("一键紧绳：力控参数非法（trim方向需 3 个 ±1，或 R(q) 无效）", ctx)
        ctx.update(t_use=t_use, t_tgt=t_tgt_raw, nd=nd, fmin=fmin_eff, fmax=fmax_eff)
        return None, ctx

    def _on_tighten_rope(self) -> None:
        """一键紧绳（事务化，D3）：TDA 恢复三缆到标准分布 t·n̂。

        门禁十三查 → 备份 → 切力矩模式/τd=0/preload=t_use → 启动 →
        成功才置 _force_recovery；任一步失败恢复备份全回滚。"""
        reason, ctx = self._tighten_gate_check()
        if reason:
            self._reject("🪢 一键紧绳", reason, recheck=lambda: self._tighten_gate_check()[0])
            return
        t_use = ctx["t_use"]

        # 事务执行：备份 → 切换 → 启动 → 成功置 flag / 失败回滚
        backup = (
            self._cl_mode,
            self.cl_edits["tau_roll"].text(),
            self.cl_edits["tau_pitch"].text(),
            self.cl_edits["preload"].text(),
        )
        try:
            self.cl_mode_combo.blockSignals(True)
            self.cl_mode_combo.setCurrentIndex(self.cl_mode_combo.findData("force"))
            self.cl_mode_combo.blockSignals(False)
            self._cl_mode = "force"
            self._apply_cl_mode_visibility()
            self.cl_edits["tau_roll"].setText("0.0")
            self.cl_edits["tau_pitch"].setText("0.0")
            self.cl_edits["preload"].setText(f"{t_use:g}")
            self._force_recovery = False
            self._start_closed_loop()
            if not self.cl_enabled:
                raise RuntimeError("启动失败（见状态行原因）")
            self._force_recovery = True
            self._tighten_cl_active = True  # 会话旗标：故障停环要弹窗告知
            self._recovery_ok_since = None  # 新一轮从零计时
            self._ctrl_status(
                f"🪢 一键紧绳：恢复中（t={t_use:g}N，TDA 分布，腕将沉降找平衡；"
                f"全缆进界 300ms 后自动转正常）"
            )
            self._safety(
                "TIGHTEN_OK",
                t=t_use,
                t_target=ctx["t_tgt"],
                fmin=ctx["fmin"],
                fmax=ctx["fmax"],
                nd=list(ctx["nd"]),
            )
        except Exception as exc:  # 事务层宽捕获，任何异常都回滚
            if self.cl_enabled:
                self._stop_closed_loop("一键紧绳失败回滚", popup=False)  # 回滚有自己的弹窗
            m, tr, tp, pl = backup
            self.cl_mode_combo.blockSignals(True)
            self.cl_mode_combo.setCurrentIndex(self.cl_mode_combo.findData(m))
            self.cl_mode_combo.blockSignals(False)
            self._cl_mode = m
            self._apply_cl_mode_visibility()
            self.cl_edits["tau_roll"].setText(tr)
            self.cl_edits["tau_pitch"].setText(tp)
            self.cl_edits["preload"].setText(pl)
            self._force_recovery = False
            self._recovery_ok_since = None
            self._reject("🪢 一键紧绳", f"🪢 一键紧绳失败已回滚：{exc}")
            self._safety("TIGHTEN_ROLLBACK", error=str(exc))

    def _goto_wrist_zero(self) -> None:
        if self.cl_enabled:
            self._reject(
                "回零",
                "闭环运行中：先停止闭环再回零",
                recheck=lambda: "闭环运行中：先停止闭环再回零" if self.cl_enabled else None,
            )
            return
        data = exports.load_named_json("wrist_zero.json")
        if not data or "motors" not in data:

            def _zero_missing():
                d = exports.load_named_json("wrist_zero.json")
                return None if (d and "motors" in d) else "尚无存储的零位"

            self._reject("回零", "尚无存储的零位（先点「存储零位」）", recheck=_zero_missing)
            return
        if not self.armed:
            self._pending_target = None
            self._ctrl_status("回零：先自动使能…")
            self._want_goto_zero = True
            self._on_enable_direct()
            return
        self._do_goto_zero(data)

    def _do_goto_zero(self, data) -> None:
        outs = {}
        clamped = []
        for m in SERVO_TARGETS:
            if not self._motor_enabled(m):
                continue
            tgt = int(data["motors"].get(str(m), self._soft_limit_base(m)))
            lim = self._clamp_to_soft_limit(m, tgt)
            if lim != tgt:
                clamped.append(m)
            outs[m] = lim
        # 回零目标合并到同一批量帧。
        if not self._send_direct_targets(outs, "GOTO_ZERO"):
            self._ctrl_status("⛔ 回零中止：批量下发失败（无 ABS 快照/串口积压）")
            return
        off = [m for m in SERVO_TARGETS if not self._motor_enabled(m)]
        note = f"🎯 回零中（{data.get('saved_at', '')}）" + (
            f" 注意: {self._motor_list_text(clamped)} 超软限位已钳制" if clamped else ""
        )
        if off:
            note += f"；未勾选 {self._motor_list_text(off)} 不回零"
        self._ctrl_status(note)

    def _on_stop(self) -> None:
        self._request_estop("急停")

    def _trip_if_over(self, sample, limits):
        """张力到达时检查每一帧，另在控制快照复查。先停，再交给界面记账。"""
        if limits is None or sample is None:
            return False
        stamp, forces = sample
        over = limits.exceeded(forces)
        if not over:
            return False
        cables = "、".join(f"C{i + 1}={forces[i]:.3f}N" for i in over)
        self._request_estop(
            f"张力过载 {cables} > 直停上限 {limits.stop:g}N", trip=limits, stamp=stamp
        )
        return True

    def _request_estop(self, reason, *, trip=None, stamp=None):
        """锁定本机运动权限后抢占入队。允许人工再次尝试 STOP，禁止自动恢复。"""
        with self._stop_lock:
            if trip is not None and self._lease_blocked and self._protect_trip is not None:
                return
            if trip is not None:
                self._protect_trip = trip
            if self._stop_pending:
                return
            self._stop_pending = self._lease_blocked = self.estop_latched = True
            self._estop_at = time.perf_counter()
            self._cl_stop_request = reason
            self._pending_hold = None
            rx = self.rx_thread
            ok, dropped = False, 0
            if self.connected and rx is not None:
                if hasattr(rx, "emergency_stop"):
                    ok, dropped = rx.emergency_stop()
                else:
                    if hasattr(rx, "drop_pending_tx"):
                        dropped = rx.drop_pending_tx()
                    try:
                        ok = rx.send(build_stop_cmd(), priority=True)
                    except TypeError:
                        ok = rx.send(build_stop_cmd())
            fields = dict(
                reason=reason,
                hold=False,
                queued=bool(ok),
                dropped_tx=dropped,
                requested_s=self._estop_at,
                tension_rx_s=stamp,
            )
            recording = self._experiment
            if recording is not None:
                recording.event("STOP_REQUEST", fields)
        self._ui_call(self._finish_estop, fields)

    def _finish_estop(self, fields):
        reason = fields["reason"]
        try:
            self._cancel_direct_motion(reason, discard_tx=False)
            self._set_arm_light()
            self._safety("ESTOP", **fields)
            state = "已排队" if fields["queued"] else "未入队，请检查连接并使用现场急停"
            if (
                fields["queued"]
                and getattr(self.rx_thread, "stop_written_at", 0.0) >= fields["requested_s"]
            ):
                state = "已写出"
                if self._stop_ack and self._stop_ack[0] >= fields["requested_s"]:
                    state = self._stop_ack[1]
            self._ctrl_status(
                f"⛔ {reason}，STOP {state}，断力矩未确认，注意腕部下垂。已锁定，需手动重新使能"
            )
        finally:
            self._stop_pending = False

"""张力采集、去皮、通道选择和阈值检查。"""

from __future__ import annotations

import math
import time

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QMessageBox

import wrist.hardware.znsv.transmitter as transmitter
import wrist.recording.safety as safety
from wrist.control.coordinates import pitch_model_deg
from wrist.control.force import F_SENSOR_MIN_N, STALE_MS
from wrist.control.position import MODEL_AXIS_SIGN
from wrist.feedback.tension import TENSION_OVERLOAD, TensionConfig, tension_evaluate
from wrist.hardware.znsv.ftdi_port import open_tension_port
from wrist.runtime.workers import _TensionPollThread
from wrist.settings import (
    TENSION_MODBUS_ADDRESS,
    TENSION_N_PER_RAW,
    TENSION_POLL_HZ,
    TENSION_POLL_HZ_WARN,
)


class SensorMixin:
    def _toggle_tension_port(self) -> None:
        """连接或断开张力采集器。变送器需独占串口，通信参数必须与设备一致。"""
        if self._tension_sensor is not None:
            self._tension_disconnect()
            return
        port = self.tension_port_combo.currentText().strip()
        if not port:
            self.tension_status.setText("张力：请先选择串口")
            return
        baud = int(self.tension_baud_combo.currentText())
        # 频率来自界面（可编辑下拉），非法值回落到缺省 200Hz 并提示。
        hz = self._tension_poll_hz_from_ui()
        if hz is None:
            self.tension_status.setText(
                f"张力：频率「{self.tension_hz_combo.currentText()}」无效，已用 {TENSION_POLL_HZ:g}Hz"
            )
            hz = TENSION_POLL_HZ
        elif hz > TENSION_POLL_HZ_WARN:
            # 不阻止，只提示：实测 250Hz 在 1280Hz 采样下会挂死设备。
            self.tension_status.setText(
                f"⚠ {hz:g}Hz 偏高：实测易致变送器挂死（需断电）；建议 200Hz"
            )
        sensor = transmitter.ZnsvTransmitter(
            address=TENSION_MODBUS_ADDRESS, hz=hz, serial_factory=open_tension_port
        )
        try:
            sensor.connect(port, baud)
        except Exception as exc:
            safety.safety_log(
                "TENSION_LINK", port=port, baud=baud, state="open_failed", error=repr(exc)
            )
            self.tension_status.setText(f"张力：连接失败（{exc}）")
            return
        self._tension_sensor = sensor
        self.tension_hz_combo.setCurrentText(f"{hz:g}")
        self._tension_link_saved.update(port=port, baud=str(baud), hz=f"{hz:g}")
        try:
            _b = int(baud)
        except (TypeError, ValueError):
            _b = 9600
        if _b < 115200:
            _hz = 1.0 / max(1e-6, (8 + 37) * 10.0 / _b + 0.001)
            self.tension_status.setText(
                f"⚠ {_b} 波特率太慢：一帧 45B 要 {(8 + 37) * 10.0 / _b * 1000:.0f} ms "
                f"→ 张力最多 ~{_hz:.0f} Hz（控制环 100 Hz 会拿旧值）"
                f"。请核对变送器的实际波特率和采样设置。"
            )
        self._tension_port_name = f"{port}@{baud}"
        self._tension_feed_count = 0
        self._tension_thread = _TensionPollThread(self, sensor, port, baud)
        self._tension_thread.finished.connect(self._tension_worker_finished)
        self._refresh_cl_param_cache()  # 首帧就能读取 GUI 侧参数快照
        self._tension_thread.start()
        self._tension_status_refresh()

    def _tension_disconnect(self, reason: str = "") -> None:
        if self.cl_enabled and self._cl_mode != "position":
            self._stop_closed_loop("张力连接正在关闭")
        self._tension_last = None
        th = self._tension_thread
        if th is not None:
            th.stop_reason = reason or "手动断开"
            th.link_status = "正在关闭串口"
            th.stop()
            if not th.wait(150):
                self._tension_status_refresh()
                return  # 驱动还在返回，保留所有者；finished 到达后完成断开
        elif self._tension_sensor is not None:
            self._tension_sensor.disconnect()
        self._finish_tension_disconnect(reason)

    def _tension_worker_finished(self) -> None:
        th = self.sender()
        if th is not None and th is self._tension_thread:
            self._finish_tension_disconnect(th.stop_reason)

    def _finish_tension_disconnect(self, reason: str) -> None:
        th, self._tension_thread = self._tension_thread, None
        if th is not None:
            th.deleteLater()
        self._tension_sensor = None
        if self.rt_window is not None:
            self.rt_window.estimate_panel.invalidate_reference()
        self._tension_last = None
        if self.cl_enabled and self._cl_mode != "position":
            self._stop_closed_loop("张力连接已断开")
        safety.safety_log(
            "TENSION_LINK",
            port=self._tension_port_name,
            state="closed",
            reason=reason or "手动断开",
        )
        if self.tension_btn is not None:
            self.tension_btn.setText("连接")
        if self.tension_status is not None:
            note = f"（{reason}）" if reason else ""
            self.tension_status.setToolTip("")
            self.tension_status.setText(f"张力：已断开{note}")
        if getattr(self, "_close_after_tension", False):
            self._close_after_tension = False
            QTimer.singleShot(0, self.close)

    def _tension_feed(self, raws) -> None:
        """每帧回调：按当前通道映射 × 系数 → _on_tension_sample（守卫/τ/CSV 自动接上）；
        同时记 8 通道原始帧与三缆张力历史（观测台走势图用）。"""
        try:
            fvals = [
                raws[ch - 1] * TENSION_N_PER_RAW[i] for i, ch in enumerate(self._tension_ch_map)
            ]
        except IndexError:
            return  # 映射越界：丢帧保运行（映射来自 UI 下拉，1..8 恒合法，防御性保留）
        # 所有模式保留三缆读数。混合模式也对角度绳执行过载和有效性检查。
        self._tension_raws_last = tuple(raws)
        zero = self._tension_zero
        self._tension_feed_count += 1
        dec = self._tension_feed_count % 5 == 0
        for i, (series, disp, v) in enumerate(
            zip(self._tension_hist, self._tension_hist_disp, fvals)
        ):
            rel_v = v - (zero[i] if zero is not None else 0.0)  # 走势画相对值
            series.append(rel_v)
            if dec:
                disp.append(rel_v)
        self._on_tension_sample(*fvals, raws=self._tension_raws_last)

    def _tension_set_zero(self) -> None:
        """本地零位：把最新一帧绝对张力记为零点（只影响观测台显示与走势；
        守卫/τ=R·f 仍用绝对张力——安全判定不吃零位）。重启或清除后失效。"""
        if self._tension_last is None:
            self.tension_status.setText("张力：还没有数据，无法设零位")
            return
        if not 0 <= time.perf_counter() - self._tension_last[0] <= STALE_MS / 1000:
            self.tension_status.setText("张力：最新一帧已过期，等新数据再设零位")
            return
        self._tension_zero = list(self._tension_last[1])
        for series, disp in zip(self._tension_hist, self._tension_hist_disp):
            series.clear()  # 曲线从新基线重画
            disp.clear()
        self.tension_status.setText("张力：本地零位已设（显示/走势为相对值；τ 与守卫仍用绝对值）")

    def _tension_clear_zero(self) -> None:
        if self._tension_zero is None:
            return
        self._tension_zero = None
        for series, disp in zip(self._tension_hist, self._tension_hist_disp):
            series.clear()
            disp.clear()
        self.tension_status.setText("张力：本地零位已清除，恢复绝对显示")

    def _set_tension_ch_map(self, cable_idx: int, ch: int) -> None:
        """观测台缆卡 CH 下拉回调：改 C_{cable+1} 的来源通道并持久化。"""
        ch = int(ch)
        if not 1 <= ch <= 8 or not 0 <= cable_idx < 3:
            return
        if self._tension_ch_map[cable_idx] == ch:
            return
        if self.cl_enabled and self._cl_mode != "position":
            self._stop_closed_loop(f"C{cable_idx + 1} 张力通道已更改")
        self._tension_last = None
        self._tension_ch_map[cable_idx] = ch
        if self.rt_window is not None:
            self.rt_window.estimate_panel.channel_changed(cable_idx)
        self._save_layout()
        if self.tension_status is not None:
            chs = "/".join(f"CH{c}" for c in self._tension_ch_map)
            self.tension_status.setText(f"张力：通道映射改为 {chs}→C1/C2/C3")

    def _tension_zero_ch(self, ch: int) -> None:
        sensor = self._tension_sensor
        if sensor is None or not sensor.connected:
            self.tension_status.setText("张力：请先连接变送器")
            return
        if (
            QMessageBox.question(
                self,
                "零点校准",
                f"CH{ch} 已空载（无负载）吗？\n校准会覆盖该路传感器零点标定。",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            != QMessageBox.StandardButton.Yes
        ):
            return
        sensor.submit_channel_command(ch, 1, f"CH{ch} 零点校准")
        self._tension_observer_zero_changed(ch)
        self.tension_status.setText(f"张力：已排队 CH{ch} 零点校准（须空载，帧间隙发送）")

    def _tension_tare_ch(self, ch: int) -> None:
        sensor = self._tension_sensor
        if sensor is None or not sensor.connected:
            self.tension_status.setText("张力：请先连接变送器")
            return
        sensor.submit_channel_command(ch, 2, f"CH{ch} 去皮")
        self._tension_observer_zero_changed(ch)
        self.tension_status.setText(f"张力：已排队 CH{ch} 去皮")

    def _tension_all_tare(self) -> None:
        sensor = self._tension_sensor
        if sensor is None or not sensor.connected:
            self.tension_status.setText("张力：请先连接变送器")
            return
        if (
            QMessageBox.question(
                self,
                "全部去皮归零",
                "对八路同时去皮归零（寄存器 0x0026 写 1）吗？",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            != QMessageBox.StandardButton.Yes
        ):
            return
        sensor.submit_all_tare()
        self._tension_observer_zero_changed()
        self.tension_status.setText("张力：已排队 全部去皮归零")

    def _tension_observer_zero_changed(self, channel: int | None = None) -> None:
        if channel is None or channel in self._tension_ch_map:
            if self.cl_enabled and self._cl_mode != "position":
                self._stop_closed_loop("张力零点已更改")
            self._tension_last = None
        if self.rt_window is not None and (channel is None or channel == self._tension_ch_map[0]):
            self.rt_window.estimate_panel.invalidate_reference()

    def _tension_status_refresh(self, stats=None) -> None:
        """链路状态 ~1Hz + 连接按钮文字同步；含最近一条写命令回执。"""
        s = self._tension_sensor
        if self.tension_btn is not None:
            self.tension_btn.setText("断开" if s is not None else "连接")
        if self.tension_status is None:
            return
        if s is None:
            self.tension_status.setText("张力：未连接")
            self.tension_status.setToolTip("")
            return
        received = s.received_at  # 本次串口会话最近一帧，由驱动的 perf_counter 打戳
        age_s = time.perf_counter() - received if received is not None else None
        age = f"{age_s * 1000:.0f}ms" if age_s is not None else "—"
        temp = s.temp_c
        chs = "/".join(f"CH{c}" for c in self._tension_ch_map)
        extra = f"  ⚠{s.error}" if s.error else ""
        last_write = s.last_write
        write = f"  写:{last_write[0]}→{last_write[1]}" if last_write else ""
        if stats is None:
            stats = getattr(s, "link_stats", dict)()
        target = stats.get("tension_target_hz", TENSION_POLL_HZ)
        latency = stats.get("tension_latency_ms")
        transport = f"FTDI {latency} ms" if latency else stats.get("tension_transport", "VCP")
        fallback = stats.get("tension_fallback")
        if fallback:
            transport += "（低延迟未启用）"
        rate_txt = f"  {transport}  设定{target:g}Hz 实收{stats.get('tension_rx_hz', 0)}Hz"
        if target > TENSION_POLL_HZ_WARN:
            rate_txt += " ⚠ 高频可能导致变送器停止响应，建议200Hz"
        tip = ["实收为最近一秒通过校验的重量帧数。FTDI 延迟为驱动回读值。"]
        if stats.get("tension_rtt_p95_ms") is not None:
            tip.append(
                f"请求到收齐回复 P95 {stats['tension_rtt_p95_ms']} ms，"
                f"最大收帧间隔 {stats['tension_gap_max_ms'] or '—'} ms"
            )
        if fallback:
            tip.append(f"已使用普通串口。原因为 {fallback}")
        self.tension_status.setToolTip("\n".join(tip))
        thread = self._tension_thread
        state = thread.link_status if thread is not None else ""
        if age_s is not None and age_s >= 1.0 and not state:
            state = "数据中断"
        self.tension_status.setText(
            f"张力：{self._tension_port_name} {chs}→C1/C2/C3"
            f"  {state} 龄{age}{rate_txt} 本次{s.sequence}帧 超时{s.timeouts} 错帧{s.protocol_errors}"
            + (f"  {temp:.1f}°C" if temp is not None else "")
            + write
            + extra
        )

    def _session_rel(self, now: float) -> float:
        """会话相对秒：张力链与 P4 链的曲线缓冲共用同一时间零点 t0。
        t0 缺失（张力先于 P4 连接）时由本帧锚定；P4 后连会清缓冲并重置
        t0（_connect_poll），基准始终一致。P1 修复：张力类
        通道原先直接存开机绝对秒，与其它通道的相对秒混画时整体跑出视野。"""
        if self.t0 is None:
            # 用收帧时刻推算零点，扣除等待 GUI 取包的时间。
            self.t0 = now
            self._session_wall_t0 = time.time() - (time.perf_counter() - now)
        return now - self.t0

    def _on_tension_sample(self, f1: float, f2: float, f3: float, *, raws=None) -> None:
        """张力样本落点（ZNSV 驱动经通道映射×系数换算后调用）：推通道缓冲并记录
        最新样本（使用收到张力帧时的单调时间）。"""
        now = time.perf_counter()
        sample = (now, (f1, f2, f3))
        self._tension_last = sample
        experiment = self._experiment
        if experiment is not None:
            raw = raws if raws is not None else (None,) * 8
            experiment.put("tension", now, (*raw, f1, f2, f3))
        if self.cl_enabled or (self._enabling and (self._protect_trip or self._want_closed_loop)):
            self._trip_if_over(sample, self._published_limits)
        rel = self._session_rel(now)
        for i, v in enumerate(sample[1], start=1):
            ch = self.channels.get(f"tension_f{i}")
            if ch is not None:
                ch.buf.append(rel, v)
        self._push_force_obs_curves(rel)
        self._tension_plot_dirty = True  # 单独连接张力口也能刷新主图
        self._update_recovery_flag([f1, f2, f3])

    def _update_recovery_flag(self, fvals) -> None:
        """三绳连续 300 ms 在工作范围内时退出恢复状态，闭环继续保持预紧。"""
        if not getattr(self, "_force_recovery", False):
            self._recovery_ok_since = None
            return
        fmin, fmax, _ok = self._effective_flimits()
        if not _ok:
            return
        if all(fmin <= v <= fmax for v in fvals):
            since = self._recovery_ok_since
            if since is None:
                self._recovery_ok_since = time.monotonic()
            elif time.monotonic() - since >= 0.3:
                self._force_recovery = False
                self._recovery_ok_since = None
                self._ui_call(
                    self._ctrl_status,
                    "🪢 恢复完成：三缆进界并稳定 300ms，闭环继续持有预紧（手动停止请按停止闭环）",
                    log=False,
                )
        else:
            self._recovery_ok_since = None

    def _push_force_obs_curves(self, rel: float) -> None:
        """τ 双向 + 张紧 t 常驻曲线（数据驱动：连着张力串口+有位姿就画，
        不依赖闭环运行——观测者视角，与控制解耦）。rel=会话相对秒。

        τ 用与控制律同一条 θ_model 链（含 δ）；无 n̂ 的位姿
        t 记 NaN（曲线断口=该位姿张紧在几何上不可定义）。"""
        pose = self._wrist_pose_now()
        if pose is None:
            return
        last = self._tension_last
        if last is None or any(not math.isfinite(v) or v < F_SENSOR_MIN_N for v in last[1]):
            return
        fvals = last[1]
        tau = self._tau_meas(pose[0], pose[1], fvals)
        if tau is not None:
            ch_r = self.channels.get("force_tau_roll_meas")
            ch_p = self.channels.get("force_tau_pitch_meas")
            if ch_r is not None:
                ch_r.buf.append(rel, tau[0])
            if ch_p is not None:
                ch_p.buf.append(rel, tau[1])
        ch_t = self.channels.get("tension_preload")
        if ch_t is not None:
            geo = self._force_geo(pose[0], pose[1])
            if geo is None:
                return
            _, nd = geo
            t_val = sum(fvals[i] * nd[i] for i in range(3)) if nd is not None else math.nan
            ch_t.buf.append(rel, t_val)

    def _set_tension_guard_saved(self, key: str, text: str) -> None:
        """守卫阈值文本实时镜像进持久存档（textChanged 驱动，无感同步）。"""
        self._tension_guard_saved[key] = text
        self._publish_limits()

    def _set_tension_link_saved(self, key: str, text: str) -> None:
        """观测台串口号/波特率/频率选择实时镜像进持久存档。"""
        self._tension_link_saved[key] = text

    def _tension_poll_hz_from_ui(self):
        """读取界面上的张力轮询频率；非法或超出合理范围返回 None。

        区间取 (0, 500]：上限按"600000 波特率下 45B/帧"的总线能力给的，
        再高只会排队丢帧，没有意义。
        """
        combo = getattr(self, "tension_hz_combo", None)
        if combo is None:
            return TENSION_POLL_HZ
        try:
            hz = float(combo.currentText().strip())
        except (TypeError, ValueError):
            return None
        if not (0 < hz <= 500):
            return None
        return hz

    def _tension_guard(self, roll_deg: float, pitch_deg: float):
        """使用直停值复核有效样本。分配和最终收绳限制使用独立的工作上限。"""
        limits = self._tension_limits()
        if not limits:
            self._stop_closed_loop("张力阈值非法，无法执行过载保护")
            return None, "⚠ 张力阈值非法"
        last = self._control_tension()
        if last is None:
            return None, None
        ts, fvals = last
        age_ms = (time.perf_counter() - ts) * 1000.0
        dr, dp = self.wrist_calib.zero_offset_deg if self.wrist_calib is not None else (0.0, 0.0)
        # 力封闭所用的实测几何也用于观测，避免几何失效被误报为张力过期。
        # 样本入口和控制拍入口已经先于几何计算执行了逐缆过载检查。
        geometry = None
        if self._cl_mode in ("impedance", "force", "tight", "c1_position"):
            geometry, issue = self._force_geometry(roll_deg, pitch_deg)
            if issue:
                self._stop_closed_loop(issue)
                return None, issue
        cfg = TensionConfig(f_min_n=limits.minimum, f_max_n=limits.stop)
        ev = tension_evaluate(
            fvals,
            age_ms,
            cfg,
            math.radians(MODEL_AXIS_SIGN[0] * roll_deg + dr),
            math.radians(pitch_model_deg(pitch_deg) + dp),
            geometry=geometry,
        )
        if ev.flags & TENSION_OVERLOAD:
            self._trip_if_over(last, limits)
        return ev, f"f=[{fvals[0]:.1f},{fvals[1]:.1f},{fvals[2]:.1f}]N"

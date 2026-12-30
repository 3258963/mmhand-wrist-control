"""P4 连接、心跳、反馈队列与界面定时器。"""

from __future__ import annotations

import queue
import struct
import time

from PySide6.QtCore import Qt, QTimer

import wrist.recording.safety as safety
from wrist.channels import WRIST_ENCODERS
from wrist.feedback.snapshot import P4_MAX_S
from wrist.hardware.p4.generated_upper_protocol import (
    CMD_STOP,
    CMD_UPLINK_MASK,
    PROTO_ACK_STATUS_QUEUED,
    PROTOCOL_HEADER,
    UPLINK_MASK_ALL_PERIODIC,
)
from wrist.hardware.p4.protocol import BAUDRATE, build_host_heartbeat_cmd, build_stop_cmd
from wrist.hardware.p4.transport import SerialRxThread
from wrist.settings import SCOPE_UPLINK_MASK, SERVO_TARGETS, TELEMETRY_PATH
from wrist.ui.plot import PLOT_HZ, PLOT_INTERVAL_MS


class ConnectionMixin:
    def _send_bytes(self, data: bytes) -> bool:
        if self._lease_blocked:
            return False
        if self.rx_thread is None:
            self._ctrl_status("未连接")
            return False
        ok = self.rx_thread.send(data)
        if not ok:
            self._ctrl_status("串口发送失败")
        return ok

    @staticmethod
    def _list_ports():
        try:
            from serial.tools import list_ports

            return [
                p.device for p in list_ports.comports() if not p.description.startswith("Bluetooth")
            ]
        except Exception:
            return []

    def _build_timers(self) -> None:
        self.drain_timer = QTimer(self)
        self.drain_timer.setTimerType(Qt.PreciseTimer)
        self.drain_timer.timeout.connect(self._timed_slot("drain", self._drain_queue))
        self.drain_timer.start(10)  # 100 FPS
        # 绘图与排空解耦：排空只管喂数据，绘图按自己的节拍取最新缓冲。
        # 绘图帧率（工具栏「帧率」下拉可改；PLOT_HZ 只是启动默认值）
        self._plot_hz = float(PLOT_HZ)
        self._plot_interval_ms = int(PLOT_INTERVAL_MS)
        self.plot_timer = QTimer(self)
        self.plot_timer.setTimerType(Qt.PreciseTimer)
        self.plot_timer.timeout.connect(self._timed_slot("plot", self._plot_tick))
        self.plot_timer.start(self._plot_interval_ms)
        self.table_timer = QTimer(self)
        self.table_timer.setTimerType(Qt.PreciseTimer)
        self.table_timer.timeout.connect(self._timed_slot("table", self._update_tables))
        self.table_timer.start(16)  # 60 Hz（差分刷新，实测 0.15ms/拍，拉满不心疼）
        self.rate_timer = QTimer(self)
        self.rate_timer.timeout.connect(self._update_status)
        self.rate_timer.start(1000)
        # 遥测心跳（仅 MMHAND_TELEMETRY 生效）：50ms 一拍，量事件循环最大停顿。
        if TELEMETRY_PATH:
            self._tele_timer = QTimer(self)
            self._tele_timer.setTimerType(Qt.PreciseTimer)
            self._tele_timer.timeout.connect(self._tele_beat)
            self._tele_timer.start(50)
        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.timeout.connect(self._send_heartbeat)
        self.heartbeat_timer.start(500)
        # 归零轮询：等待 SYSTEM_STATUS 清多圈未知位。
        self._zero_timer = QTimer(self)
        self._zero_timer.timeout.connect(self._on_zero_poll)
        # 限速斜坡：分步逼近目标。
        self._ramp_timer = QTimer(self)
        self._ramp_timer.setTimerType(Qt.PreciseTimer)
        self._ramp_timer.timeout.connect(self._on_ramp_tick)
        # 可选旧格式对照表与闭环同起同停。实验目录中的原始反馈不依赖此定时器。
        self._direct_log_timer = QTimer(self)
        self._direct_log_timer.setTimerType(Qt.PreciseTimer)
        self._direct_log_timer.timeout.connect(self._record_direct_row)
        # 使能准入确认轮询。
        self._admit_timer = QTimer(self)
        self._admit_timer.timeout.connect(self._on_admit_poll)
        self._enable_delay = QTimer(self)
        self._enable_delay.setSingleShot(True)
        self._enable_delay.timeout.connect(self._finish_enable_start)
        # 负反馈闭环 100Hz。
        self._cl_timer = QTimer(self)
        self._cl_timer.timeout.connect(self._cl_tick)
        self._cl_stop_request = None  # 工作线程自停标志（非 None 即停）
        self._cl_loop = None  # 当前 workers._ClLoopThread 实例
        self._cl_tick_count = 0  # 控制拍计数（各模式分支共用，__init__ 就给初值）
        self._ui_drain_timer = QTimer(self)
        self._ui_drain_timer.timeout.connect(self._drain_ui_queue)
        self._ui_drain_timer.start(20)  # GUI 侧每 20ms 执行一次投递动作
        # 闭环参数快照：GUI 线程 50 ms 一次，工作线程只读（不在工作线程碰控件）
        self._cl_param_ts = 0.0
        self._cl_snap = None  # GUI 侧文本/勾选快照（工作线程只读）
        self._cl_snapshot_timer = QTimer(self)
        self._cl_snapshot_timer.timeout.connect(self._refresh_cl_param_cache)
        self._cl_snapshot_timer.start(50)

    def _send_heartbeat(self) -> None:
        if self._lease_blocked:
            return
        if self.cl_enabled and self._cl_stop_request is not None:
            return
        if self.cl_enabled and time.monotonic() - self._last_tick_at > P4_MAX_S:
            self._stop_closed_loop("控制线程超时")
            return
        if self.connected and self.rx_thread is not None:
            self.rx_thread.send(build_host_heartbeat_cmd())

    def _toggle_connect(self) -> None:
        if self.connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        port = self.port_combo.currentText().strip()
        if not port:
            self.status_label.setText("请先选择 P4 串口")
            return
        if self.connected or self.rx_thread is not None:
            return
        self.rx_queue = queue.Queue()
        self._link_rates = {}
        self._plot_changes = 0
        self._plot_change_s = None
        self.rx_thread = SerialRxThread(port, self.rx_queue)
        self.rx_thread.start()
        self._connect_port = port
        self._connect_deadline = time.monotonic() + 2.0
        self.connect_btn.setEnabled(False)
        self.status_label.setText(f"正在连接 {port} …")
        QTimer.singleShot(20, self._connect_poll)

    def _connect_poll(self) -> None:
        """非阻塞连接轮询：串口打开/失败/超时都在定时器里处理，不卡 GUI。"""
        t = self.rx_thread
        if t is None:
            self.connect_btn.setEnabled(True)
            return
        if t.error is not None:
            self.status_label.setText(f"连接失败: {t.error}")
            self.rx_thread = None
            self.connect_btn.setEnabled(True)
            return
        if t.serial is None:
            if time.monotonic() < self._connect_deadline:
                QTimer.singleShot(20, self._connect_poll)
            else:
                self.status_label.setText("连接超时")
                t.stop_event.set()
                self.rx_thread = None
                self.connect_btn.setEnabled(True)
            return
        self.connected = True
        self.status_info.clear()
        self._overload_motors.clear()
        self._status_rx_at = 0.0
        self.last_servo_abs_all = None
        for j in WRIST_ENCODERS:
            self._axis_filter[j].reset()
            self._enc_filt_raw[j] = None
        self._set_arm_light()
        self.t0 = self._session_wall_t0 = None
        self._reset_plot_snapshot()
        # 新会话从空白开始：清曲线缓冲与频率统计，避免跨会话残留。
        for ch in self.channels.values():
            ch.buf.clear()
        for dq in self.rate_counters.values():
            dq.clear()
        self._latest_t = None
        self._update_plot()
        self.connect_btn.setText("断开")
        self.connect_btn.setEnabled(True)
        self.status_label.setText(f"已连接 {self._connect_port} @ {BAUDRATE}")
        self.bw_label.setText("带宽: 精简(+遥测+单圈)")
        # 只保留示波器需要的上行流，腾出带宽（P4 重启后自动恢复全开）。
        mask_cmd = (
            bytes([PROTOCOL_HEADER, 1 + 1 + 4, CMD_UPLINK_MASK])
            + struct.pack(">I", SCOPE_UPLINK_MASK)
            + bytes([0xFF])
        )
        if self.rx_thread is not None:
            self.rx_thread.block_normal = self._lease_blocked
            if not self._lease_blocked:
                self.rx_thread.send(mask_cmd)

    def _disconnect(self) -> None:
        was_armed = self.armed or self._admit_timer.isActive() or self._enable_delay.isActive()
        self._cancel_direct_motion("断开连接")
        if self.rx_thread is not None:
            if was_armed:
                self.rx_thread.send(build_stop_cmd())
            # 恢复全开，避免官方上位机后续连接时缺遥测流。
            restore = (
                bytes([PROTOCOL_HEADER, 1 + 1 + 4, CMD_UPLINK_MASK])
                + struct.pack(">I", UPLINK_MASK_ALL_PERIODIC)
                + bytes([0xFF])
            )
            self.rx_thread.send(restore)
            self.rx_thread.stop_event.set()
            # 不再同步等 2 s：串口写阻塞时会把 GUI 一起拖死。
            self.rx_thread.join(timeout=0.3)
            self.rx_thread = None
        self.connected = False
        self.status_info.clear()
        self._overload_motors.clear()
        self.rx_queue = queue.Queue()  # 旧会话延迟到达的绘图事件不得进入下次会话
        self._link_rates = {}
        self.rate_label.clear()
        self.rate_label.setToolTip("")
        self._set_arm_light()
        self.connect_btn.setText("连接")
        self.connect_btn.setEnabled(True)
        self.bw_label.setText("带宽: 全开")

    def _drain_queue(self) -> None:
        had_data = False
        for _ in range(4000):
            try:
                item = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            had_data = True
            kind = item[0]
            if kind == "safety_tx":
                _, written, action = item
                safety.safety_log(action + "_WRITTEN", written_s=written)
                if action == "STOP" and self.estop_latched and written >= self._estop_at:
                    self._ctrl_status("⛔ STOP 已写出，尚未确认设备断力矩")
                continue
            if kind == "motion_expired":
                self._block_lease()
                self._stop_closed_loop(item[1], hold=False)
                continue
            if kind == "error":
                self.status_label.setText(f"串口错误: {item[1]}")
                if self.cl_enabled or self.armed:
                    self._block_lease()
                self._disconnect()
                if self.estop_latched:
                    self._ctrl_status(f"⛔ STOP 执行状态未知，{item[1]}")
                return
            t, payload = item[1], item[2]
            rel = self._session_rel(t)
            self._latest_t = rel
            if kind in self.rate_counters:
                self.rate_counters[kind].append(rel)
            if kind == "enc_raw":
                invalid = any(not 0 <= payload[j] < 16384 for j in WRIST_ENCODERS)
                with self._feedback_lock:
                    for index, j in enumerate(WRIST_ENCODERS):
                        value = payload[j]
                        self.channels[f"enc_raw_{j}"].buf.append(rel, value)
                        if len(item) == 4:
                            # 接收线程已经逐帧滤波，界面只复制本帧的两个值。
                            self._enc_filt_raw[j] = item[3][index]
                        else:
                            self._encoder_filter_update(j, value)
                if invalid and self.cl_enabled:
                    self._stop_closed_loop("腕部磁编断线")
            elif kind == "servo_abs":
                # 与 servo_abs_all 同一帧，仅由完整帧原子更新 ABS 通道。
                pass
            elif kind == "servo_raw":
                for i, m in enumerate(SERVO_TARGETS):
                    self.channels[f"m{m}_raw"].buf.append(rel, payload[i])
            elif kind == "servo_telem":
                with self._feedback_lock:
                    for field in ("speed", "load", "current", "volt", "temp"):
                        for i, m in enumerate(SERVO_TARGETS):
                            self.channels[f"m{m}_{field}"].buf.append(rel, payload[field][i])
            elif kind == "status":
                previous = self._p4_overload_reason()
                with self._feedback_lock:
                    self.status_info = payload
                    self._status_rx_at = t
                self._handle_p4_status(previous)
            elif kind == "overload":
                previous = self._p4_overload_reason()
                self._overload_motors = payload
                self._handle_p4_status(previous)
            elif kind == "ack":
                # P4 HostAckPublisher 顺序为命令、设备状态、执行结果。仅合并普通成功提示。
                cmd, _state, status = payload
                if cmd == CMD_STOP:
                    safety.safety_log("STOP_ACK", status=status, state=_state, rx_s=t)
                    written = getattr(self.rx_thread, "stop_written_at", 0.0)
                    if self.estop_latched and t >= written >= self._estop_at:
                        result = {0: "返回成功", PROTO_ACK_STATUS_QUEUED: "已在设备排队"}.get(
                            status, f"被拒绝（状态 {status}）"
                        )
                        self._stop_ack = (written, result)
                        self._ctrl_status(f"⛔ STOP {result}，实际断力矩未确认")
                        continue
                if status in (0, PROTO_ACK_STATUS_QUEUED):
                    if self.estop_latched or rel - getattr(self, "_ack_last_rel", -1.0) < 1.0:
                        continue
                    self._ack_last_rel = rel
                    result = "OK" if status == 0 else "已入队"
                    self._ctrl_status(f"ACK 0x{cmd:02X}: {result}（高频节流显示）", log=False)
                else:
                    status_txt = {
                        1: "状态拒绝",
                        3: "缺Manual",
                        4: "数据非法",
                        6: "Manual CRC不符",
                        7: "缺标定",
                    }.get(status, str(status))
                    self._ctrl_status(f"⚠ ACK 0x{cmd:02X}: {status_txt}")
                    self._safety("ACK_REJECT", cmd=cmd, status=status, state=_state)
            elif kind == "route":
                self.route_info = payload
            elif kind == "servo_range":
                self.servo_range = payload
            elif kind == "servo_abs_all":
                live = getattr(self.rx_thread, "feedback", None)
                if live is not None:
                    live.gui_received(t)
                with self._feedback_lock:
                    self.last_servo_abs_all = payload
                    for m in SERVO_TARGETS:
                        self.channels[f"m{m}_abs"].buf.append(rel, payload[m])
        # 数据已进缓冲：只置脏标记，由 plot_timer 按 PLOT_HZ 取最新数据重绘。
        if had_data:
            self._plot_dirty = True

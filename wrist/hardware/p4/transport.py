# SPDX-License-Identifier: Apache-2.0
# MM-Hand © 2026 The University of Hong Kong and Shenzhen Loop Area Institute (SLAI).
# Adapted for wrist feedback, queue management and threaded serial I/O. See NOTICE.md.

"""P4 收发线程。普通队列和运动目标分开管理，STOP 优先。"""

from __future__ import annotations

import math
import queue
import threading
import time

import serial

import wrist.recording.experiment as wrist_experiment
import wrist.recording.trace as force_trace
from wrist.channels import WRIST_ENCODERS
from wrist.feedback.link import WristRxFeedback
from wrist.hardware.p4.frame_decoder import FrameDecoder
from wrist.hardware.p4.generated_upper_protocol import (
    P4_TIMESTAMP_BYTES,
    PACKET_TYPE_ENCODER_RAW,
    PACKET_TYPE_FAULT_STATUS,
    PACKET_TYPE_PROTO_ACK,
    PACKET_TYPE_SERVO_ANGLE,
    PACKET_TYPE_SERVO_LOGICAL_RANGE,
    PACKET_TYPE_SERVO_RAW,
    PACKET_TYPE_SERVO_ROUTE_STATUS,
    PACKET_TYPE_SERVO_TELEM,
    PACKET_TYPE_SYSTEM_STATUS,
    PROTOCOL_HEADER,
    PROTOCOL_TAIL,
)
from wrist.hardware.p4.protocol import (
    BAUDRATE,
    DISCONNECT_SENTINEL,
    ENCODER_COUNT,
    SYSTEM_FAULT_OVERLOAD,
    SYSTEM_STATE_UNCONTROLLABLE,
    build_stop_cmd,
    parse_fault_status_packet,
    parse_proto_ack,
    parse_servo_angle_packet,
    parse_servo_logical_range_packet,
    parse_servo_raw_packet,
    parse_servo_route_status_packet,
    parse_servo_telem_packet,
    parse_system_status_packet,
)
from wrist.settings import SERIAL_WRITE_TIMEOUT_S, SERVO_TARGETS


class SerialRxThread(threading.Thread):
    """串口接收线程：解码帧并推送解析结果到队列。"""

    def __init__(self, port: str, out_queue: queue.Queue):
        super().__init__(daemon=True)
        self.port = port
        self.out_queue = out_queue
        self.stop_event = threading.Event()
        self.serial = None
        self.error = None
        # 所有下行字节经此队列由本线程统一写出，避免 GUI 线程直接写串口。
        self.tx_queue: queue.Queue = queue.Queue()
        # 急停专用抢占通道：不走 FIFO，_drain_tx 每次先写它。
        self.tx_priority: queue.Queue = queue.Queue()
        self._motion_lock = threading.RLock()
        self._motion = None
        self.motion_epoch = 0
        self.block_normal = False
        # 真实连接在启动时建立专用快照；未启动的内存串口仍可走缓存回放。
        self.feedback = None
        self.experiment = None
        self._encoder_lost = False
        self.stop_written_at = 0.0

    def cancel_motion(self):
        with self._motion_lock:
            if self._motion is not None:
                self._motion[1].record.result = -2
            self._motion = None
            self.motion_epoch += 1

    def send_motion(self, frame, epoch, valid_until=math.inf):
        """只保留本轮最新的完整运动帧。事件表示串口已完整写出。"""
        with self._motion_lock:
            if self.block_normal or self.stop_event.is_set() or epoch != self.motion_epoch:
                return None
            ticket = threading.Event()
            ticket.record = force_trace.WriteRecord(time.perf_counter())
            if self._motion is not None:
                self._motion[1].record.result = -1
            self._motion = frame, ticket, valid_until
            return ticket

    def send(self, data: bytes, priority: bool = False) -> bool:
        """把下行帧交给 RX 线程统一写出；priority=True 走急停抢占通道。

        为什么要抢占：STOP 原先和普通运动指令共用一条 FIFO，最坏要排在
        200 帧 0xD3 批量目标之后（约 280ms）才轮得到写出，急停就变成了"慢停"。
        """
        with self._motion_lock:
            if self.stop_event.is_set() or (self.block_normal and not priority):
                return False
            (self.tx_priority if priority else self.tx_queue).put(data)
            return True

    def emergency_stop(self):
        """与普通帧入队互斥；写串口期间不持锁，禁止排在 STOP 后的旧目标复活。"""
        with self._motion_lock:
            self.block_normal = True
            dropped = self.drop_pending_tx()
            return self.send(build_stop_cmd(), priority=True), dropped

    def send_hold(self, frame, valid_until):
        """保持也依赖实测位置，排队超时或被急停取消后不得补发。"""
        with self._motion_lock:
            if self.stop_event.is_set() or self.block_normal:
                return False
            self.tx_priority.put((self.motion_epoch, valid_until, frame))
            return True

    def drop_pending_tx(self) -> int:
        """丢弃尚未写出的普通下行帧（急停时先清队列，免得旧目标抢先落地）。"""
        self.cancel_motion()
        dropped = 0
        while True:
            try:
                self.tx_queue.get_nowait()
                dropped += 1
            except queue.Empty:
                return dropped

    def _drain_tx(self) -> None:
        while True:
            ticket = None
            action = None
            epoch = self.motion_epoch
            valid_until = math.inf
            try:
                data = self.tx_priority.get_nowait()
                if isinstance(data, tuple):  # 有时效的保持指令，人工急停仍是裸帧
                    epoch, valid_until, data = data
                    action = "HOLD"
                elif data == build_stop_cmd():
                    action = "STOP"
            except queue.Empty:
                if self.block_normal:
                    return
                try:
                    data = self.tx_queue.get_nowait()
                except queue.Empty:
                    with self._motion_lock:
                        if self._motion is None:
                            return
                        epoch = self.motion_epoch
                        data, ticket, valid_until = self._motion
                        self._motion = None
            if action != "STOP" and (self.block_normal or epoch != self.motion_epoch):
                if ticket is not None:
                    ticket.record.result = -2
                continue
            if time.perf_counter() > valid_until:
                if ticket is not None:
                    ticket.record.result = -3
                self.block_normal = True
                self.drop_pending_tx()
                self.out_queue.put(("motion_expired", "运动或保持指令过期，已停止续租"))
                return
            if self.serial is None:
                if ticket is not None:
                    ticket.record.result = -4
                return
            try:
                started = time.perf_counter()
                if self.serial.write(data) != len(data):
                    raise OSError("tx write incomplete")
                if action:
                    written = time.perf_counter()
                    if action == "STOP":
                        self.stop_written_at = written
                    self.out_queue.put(("safety_tx", written, action))
                    experiment = self.experiment
                    if experiment is not None:
                        experiment.event(action + "_WRITTEN", dict(written_s=written))
                if ticket is not None:
                    ticket.record.written = time.perf_counter()
                    ticket.record.result = 2
                    ticket.set()
                    if self.feedback is not None:
                        self.feedback.motion_written(
                            ticket.record.written - started, started - ticket.record.queued
                        )
            except (serial.SerialException, OSError) as exc:
                if ticket is not None:
                    ticket.record.result = -4
                self.block_normal = True
                self.drop_pending_tx()
                self.error = f"{action or '串口'} 写出失败，设备状态未知：{exc}"
                self.out_queue.put(("error", self.error))
                self.stop_event.set()
                return

    def run(self) -> None:
        self.feedback = WristRxFeedback()
        try:
            # 无数据只等待首字节。短超时让同一线程及时检查优先下行。
            self.serial = serial.Serial(
                port=self.port,
                baudrate=BAUDRATE,
                timeout=0.002,
                write_timeout=SERIAL_WRITE_TIMEOUT_S,
            )
        except serial.SerialException as exc:
            self.error = str(exc)
            self.stop_event.set()
            self.out_queue.put(("error", str(exc)))
            return
        decoder = FrameDecoder(PROTOCOL_HEADER, PROTOCOL_TAIL)
        while not self.stop_event.is_set():
            self._drain_tx()
            if self.stop_event.is_set():
                break
            try:
                started = time.perf_counter()
                chunk = self.serial.read(min(4096, self.serial.in_waiting or 1))
                received = time.perf_counter()
                self.feedback.read_done(received - started, len(chunk), self.out_queue.qsize())
                for packet_type, payload in decoder.feed(chunk):
                    body, p4_ms = payload, None
                    if len(payload) >= P4_TIMESTAMP_BYTES:
                        body = payload[:-P4_TIMESTAMP_BYTES]
                        p4_ms = int.from_bytes(payload[-P4_TIMESTAMP_BYTES:], "big")
                    self._dispatch(packet_type, body, received, p4_ms)
            except Exception as exc:
                # 解包异常和串口读失败均不得留下可写的旧运动帧。
                self.error = f"rx failed: {exc}"
                self.block_normal = True
                self.stop_event.set()
                self.drop_pending_tx()
                self.out_queue.put(("error", self.error))
                break
        # 退出前把已排队的下行（如断开时的恢复掩码/STOP）写完再关串口。
        if self.error is None:
            self._drain_tx()
        try:
            self.serial.close()
        except Exception:
            pass

    def _dispatch(self, packet_type: int, body: bytes, now=None, p4_ms=None) -> None:
        if now is None:
            now = time.perf_counter()
        live = self.feedback
        experiment = self.experiment
        if packet_type == PACKET_TYPE_ENCODER_RAW and len(body) >= ENCODER_COUNT * 2:
            vals = [(body[i * 2] << 8) | body[i * 2 + 1] for i in range(ENCODER_COUNT)]
            vals = [math.nan if v == DISCONNECT_SENTINEL else v for v in vals]
            if live is not None:
                filtered = live.encoder(now, vals, p4_ms)
                lost = None in filtered
                if lost and not self._encoder_lost:
                    self.cancel_motion()
                self._encoder_lost = lost
                self.out_queue.put(("enc_raw", now, vals, filtered))
            else:
                self.out_queue.put(("enc_raw", now, vals))
            if experiment is not None:
                seq = live.frame_sequences()[1] if live is not None else None
                experiment.put("encoder", now, (p4_ms, seq, *(vals[j] for j in WRIST_ENCODERS)))
        elif packet_type == PACKET_TYPE_SERVO_ANGLE:
            angles = parse_servo_angle_packet(body)
            if angles:
                if live is not None:
                    live.position(now, angles, p4_ms)
                self.out_queue.put(("servo_abs", now, [angles[i] for i in SERVO_TARGETS]))
                self.out_queue.put(("servo_abs_all", now, angles))
                if experiment is not None:
                    seq = live.frame_sequences()[0] if live is not None else None
                    experiment.servo(
                        now, p4_ms, "abs", tuple(angles[i] for i in SERVO_TARGETS), seq
                    )
        elif packet_type == PACKET_TYPE_PROTO_ACK:
            ack = parse_proto_ack(body)
            if ack:
                self.out_queue.put(("ack", now, list(ack)))
        elif packet_type == PACKET_TYPE_SERVO_ROUTE_STATUS:
            route = parse_servo_route_status_packet(body)
            if route:
                self.out_queue.put(
                    (
                        "route",
                        now,
                        {
                            "scan_state": route["scan_state"],
                            "controllable_bitmap": route["controllable_bitmap"],
                            "valid_bitmap": route["valid_bitmap"],
                        },
                    )
                )
        elif packet_type == PACKET_TYPE_SERVO_RAW:
            raws = parse_servo_raw_packet(body)
            if raws:
                self.out_queue.put(("servo_raw", now, [raws[i] for i in SERVO_TARGETS]))
                if experiment is not None:
                    experiment.servo(now, p4_ms, "raw", tuple(raws[i] for i in SERVO_TARGETS))
        elif packet_type == PACKET_TYPE_SERVO_LOGICAL_RANGE:
            rng = parse_servo_logical_range_packet(body)
            if rng:
                bitmap, mins, maxs = rng
                self.out_queue.put(
                    (
                        "servo_range",
                        now,
                        {
                            "bitmap": int(bitmap),
                            "min": list(mins),
                            "max": list(maxs),
                        },
                    )
                )
        elif packet_type == PACKET_TYPE_SERVO_TELEM:
            telem = parse_servo_telem_packet(body)
            if telem:
                speeds, loads, currents, volts, temps = telem
                if live is not None:
                    live.speed(now, (speeds[i] for i in SERVO_TARGETS))
                fields = {
                    "speed": [speeds[i] for i in SERVO_TARGETS],
                    "load": [loads[i] for i in SERVO_TARGETS],
                    "current": [currents[i] for i in SERVO_TARGETS],
                    "volt": [volts[i] / 10.0 for i in SERVO_TARGETS],
                    "temp": [float(temps[i]) for i in SERVO_TARGETS],
                }
                self.out_queue.put(("servo_telem", now, fields))
                if experiment is not None:
                    experiment.servo(
                        now,
                        p4_ms,
                        "telem",
                        tuple(
                            value for k in wrist_experiment.SERVO_FIELDS[2:] for value in fields[k]
                        ),
                    )
        elif packet_type == PACKET_TYPE_FAULT_STATUS:
            fault = parse_fault_status_packet(body)
            if fault:
                mask, loads, hw_status = fault
                if live is not None:
                    live.overload(bool(mask))
                    if mask:
                        self.cancel_motion()
                self.out_queue.put(
                    ("overload", now, {m: load for m, load in enumerate(loads) if mask & (1 << m)})
                )
                if experiment is not None and mask:
                    experiment.put(
                        "event",
                        now,
                        (
                            "P4_OVERLOAD",
                            dict(p4_ms=p4_ms, mask=mask, loads=loads, status=hw_status),
                        ),
                    )
        elif packet_type == PACKET_TYPE_SYSTEM_STATUS:
            st = parse_system_status_packet(body)
            if st:
                info = {
                    "state": st[0],
                    "control_enabled": st[1],
                    "owner": st[2],
                    "control_mode": st[3],
                    "faults": st[5],
                    "servo_online": st[12],
                    "encoder_online": st[13],
                    "can_online": st[14],
                    "multiturn_unknown": st[7],
                    # 固件只执行活动域内的批量目标，上位机据此核对所选电机。
                    "active_motor_mask": st[8] if len(st) > 8 else 0,
                    "pending_generation": st[32] if st[35] else None,
                    "applied_generation": st[33] if st[35] else None,
                    "direct_reject": st[34],
                }
                if live is not None:
                    reason = ""
                    if info["state"] == SYSTEM_STATE_UNCONTROLLABLE:
                        reason = "P4 不可控"
                    elif info["faults"] & SYSTEM_FAULT_OVERLOAD:
                        reason = "P4 舵机过载"
                    live.status(now, info, reason)
                    if reason:
                        self.cancel_motion()
                        if experiment is not None:
                            experiment.put(
                                "event", now, ("P4_FAULT", dict(info, reason=reason, p4_ms=p4_ms))
                            )
                self.out_queue.put(("status", now, info))

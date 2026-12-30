"""单次 P4 串口会话的闭环输入。收帧线程发布，控制线程只取完整快照。"""

from math import isfinite, nan
from threading import Condition, Lock
from time import perf_counter
from types import MappingProxyType

from wrist.feedback.filter import WristAxisFilter, unwrap_counts
from wrist.feedback.snapshot import Feedback


def filter_axis(axis, previous, raw):
    """先跨圈解绕，再进行中值和 EMA 滤波。断线不能沿用上次有效值。"""
    if not isfinite(raw) or not 0 <= raw < 16384:
        axis.reset()
        return None
    if previous is not None:
        raw = unwrap_counts(raw, previous)
    return axis.update(raw)


class WristRxFeedback:
    """每次连接新建。GUI 事件延迟或清图不能改变控制反馈及其原始时间。"""

    def __init__(self):
        self._lock = Lock()
        self._new_position = Condition(self._lock)
        self._filters = (WristAxisFilter(), WristAxisFilter())
        self._enc = ((nan, nan, None),) * 2
        self._abs = ()
        self._motors = self._speeds = ((nan, nan),) * 3
        self._status = MappingProxyType({})
        self._status_at = 0.0
        self._abs_seq = self._enc_seq = 0
        self._abs_ms = self._enc_ms = None
        self._fault = ""
        self._overload = False
        self._last_abs = None
        self._last_enc = self._last_tension = None
        self._last_report = perf_counter()
        self._prev = (0, 0)
        self._reset_stats()

    def _reset_stats(self):
        self._reads = self._bytes = self._writes = self._batches = 0
        self._ticks = self._used = self._q_peak = 0
        self._used_enc = self._used_tension = 0
        self._max_read = self._max_write = self._max_wait = 0.0
        self._max_age = self._max_gui = 0.0
        self._max_gap = 0.0

    def encoder(self, stamp, values, p4_ms):
        with self._lock:
            self._enc = tuple(
                (stamp, raw, filter_axis(axis, old[2], raw))
                for axis, old, raw in zip(self._filters, self._enc, values[16:18])
            )
            self._enc_seq += 1
            self._enc_ms = p4_ms
            return tuple(x[2] for x in self._enc)

    def position(self, stamp, values, p4_ms):
        full = tuple(values)
        motors = tuple((stamp, x) for x in full[27:30])
        with self._lock:
            prior = self._motors[0][0]
            if stamp != prior:
                self._batches += 1
                if isfinite(prior):
                    self._max_gap = max(self._max_gap, stamp - prior)
            self._abs, self._motors = full, motors
            self._abs_seq += 1
            self._abs_ms = p4_ms
            self._new_position.notify()

    def wait_position(self, previous, deadline):
        """仅在本拍末段等新位置，已有新帧直接返回，断流也不越过保护时钟。"""
        with self._new_position:
            while self._abs_seq == previous:
                remaining = deadline - perf_counter()
                if remaining <= 0:
                    return False
                self._new_position.wait(remaining)
            return True

    def speed(self, stamp, values):
        with self._lock:
            self._speeds = tuple((stamp, v) for v in values)

    def status(self, stamp, info, fault=""):
        with self._lock:
            self._status = MappingProxyType(dict(info))
            self._status_at, self._fault = stamp, fault

    def overload(self, active):
        with self._lock:
            self._overload = active

    def frame_sequences(self):
        """给原始记录关联控制快照，同一批收帧的主机时间可能完全相同。"""
        with self._lock:
            return self._abs_seq, self._enc_seq

    def snapshot(self, tension, *, control=False):
        with self._lock:
            now = perf_counter()
            if control:
                self._ticks += 1
                if self._enc_seq and self._enc_seq != self._last_enc:
                    self._last_enc = self._enc_seq
                    self._used_enc += 1
                if tension and tension[0] != self._last_tension:
                    self._last_tension = tension[0]
                    self._used_tension += 1
                if self._abs_seq:
                    self._max_age = max(self._max_age, now - self._motors[0][0])
                    if self._abs_seq != self._last_abs:
                        self._last_abs = self._abs_seq
                        self._used += 1
            return Feedback(
                now,
                self._enc,
                self._motors,
                (tension[0], tuple(tension[1])) if tension is not None else None,
                self._status_at,
                self._status,
                self._abs,
                self._speeds,
                self._abs_seq,
                self._enc_seq,
                self._abs_ms,
                self._enc_ms,
                self._fault or ("P4 舵机过载" if self._overload else ""),
            )

    def read_done(self, elapsed, size, pending):
        with self._lock:
            self._reads += 1
            self._bytes += size
            self._max_read = max(self._max_read, elapsed)
            self._q_peak = max(self._q_peak, pending)

    def motion_written(self, elapsed, wait):
        with self._lock:
            self._writes += 1
            self._max_write = max(self._max_write, elapsed)
            self._max_wait = max(self._max_wait, wait)

    def gui_received(self, stamp):
        with self._lock:
            self._max_gui = max(self._max_gui, perf_counter() - stamp)

    def report(self):
        """用实际经过时间计算窗口速率。统计峰值在每次读取后重新计数。"""
        with self._lock:
            now = perf_counter()
            elapsed = max(now - self._last_report, 1e-6)

            def hz(count):
                return round(count / elapsed, 1)

            def ms(seconds):
                return round(seconds * 1000, 2)

            rates = dict(
                span_s=round(elapsed, 3),
                abs_hz=hz(self._abs_seq - self._prev[0]),
                enc_hz=hz(self._enc_seq - self._prev[1]),
                abs_batch_hz=hz(self._batches),
                control_hz=hz(self._ticks),
                used_abs_hz=hz(self._used),
                motion_tx_hz=hz(self._writes),
                used_enc_hz=hz(self._used_enc),
                used_tension_hz=hz(self._used_tension),
                read_n=self._reads,
                rx_bytes=self._bytes,
                rx_q_max=self._q_peak,
                read_max_ms=ms(self._max_read),
                write_max_ms=ms(self._max_write),
                tx_wait_max_ms=ms(self._max_wait),
                abs_gap_max_ms=ms(self._max_gap),
                gui_abs_max_ms=ms(self._max_gui),
                ctrl_abs_max_ms=ms(self._max_age),
                abs_age_ms=ms(now - self._motors[0][0]) if self._abs_seq else None,
            )
            self._prev = (self._abs_seq, self._enc_seq)
            self._last_report = now
            self._reset_stats()
            return rates

"""闭环定时线程和张力采样线程，窗口状态通过快照传递。"""

from __future__ import annotations

import sys
import threading
import time

from PySide6.QtCore import QObject, QThread

import wrist.recording.safety as safety


class _ClLoopThread(QThread):
    """按单调时钟调度闭环。使用实际周期并跳过已经错过的拍。"""

    def __init__(self, win, period_s: float = 0.01):
        super().__init__(win if isinstance(win, QObject) else None)
        self._win = win
        self._period = float(period_s)
        self._halt = False

    def stop(self) -> None:
        self._halt = True

    def run(self) -> None:
        win = self._win
        period = self._period
        try:
            import sys as _sys

            _sys.setswitchinterval(0.001)
        except Exception:
            pass
        try:
            import ctypes as _ct

            _k32 = _ct.windll.kernel32
            _k32.SetThreadPriority(_k32.GetCurrentThread(), 2)  # HIGHEST
        except Exception:
            pass
        live = getattr(win.rx_thread, "feedback", None)
        t_next = time.perf_counter()
        while not self._halt:
            if win._cl_stop_request is not None:
                break
            started = time.perf_counter()
            try:
                win._cl_tick()
            except Exception as exc:
                win._stop_closed_loop(f"控制线程异常：{exc!r}")
                try:
                    win._safety("CL_THREAD_DIED", err=repr(exc))
                except Exception:
                    pass
                break
            # 仍按 100 Hz 绝对时钟设截止时间。最后 1/4 周期允许新 ABS 提前唤醒，
            # 无 ABS 照常执行超时/保护。调度迟到后重锚，避免紧接着补一拍。
            t_next += period
            if t_next - started < 0.75 * period:
                t_next = started + period
            if win._cl_stop_request is not None or self._halt:
                break
            wake_at = max(started + 0.75 * period, t_next - 0.25 * period) if live else t_next
            gap = wake_at - time.perf_counter()
            if gap > 0:
                time.sleep(gap)
            if live is not None and not self._halt:
                live.wait_position(win._cl_abs_seq, t_next)


class _TensionPollThread(QThread):
    """同一线程串行执行采集和重开；只有通过校验的重量帧才能确认恢复。"""

    _no_frame_s = 2.0
    _retry_initial_s = 0.5
    _retry_max_s = 5.0

    def __init__(self, win, sensor, port="", baud=600000):
        super().__init__(win if isinstance(win, QObject) else None)
        self._win = win
        self._sensor = sensor
        self._port_name = str(port or "")
        self._baud = int(baud or 600000)
        self._stop_event = threading.Event()
        self._reconnects = 0
        self.link_status = "等待首帧"
        self.stop_reason = ""

    def stop(self) -> None:
        self._stop_event.set()

    def _log(self, state, **detail):
        experiment = getattr(self._win, "_experiment", None)
        if experiment is not None:
            experiment.event(
                "TENSION_LINK", dict(port=self._port_name, baud=self._baud, state=state, **detail)
            )
        safety.safety_log(
            "TENSION_LINK", port=self._port_name, baud=self._baud, state=state, **detail
        )

    def run(self) -> None:
        sys.setswitchinterval(0.001)
        try:
            self._poll_loop()
        except Exception as exc:
            self.stop_reason = f"采集线程退出：{exc!r}"
            self._log("worker_failed", error=repr(exc))
        finally:
            try:
                self._sensor.disconnect()
            except Exception as exc:
                self._log("close_failed", error=repr(exc))

    def _poll_loop(self) -> None:
        sensor = self._sensor
        last_frame = time.perf_counter()
        healthy_since = None
        delay = self._retry_initial_s
        attempt = 0
        fault = ""
        last_feed_error = None
        self._log("opened")
        while not self._stop_event.is_set():
            if fault:
                if not self._port_name:
                    self.stop_reason = fault
                    return
                attempt += 1
                self.link_status = f"第 {attempt} 次重连，{delay:g} 秒后重试 · {fault}"
                self._log("retry", attempt=attempt, wait_s=delay, reason=fault)
                try:
                    sensor.disconnect()
                except Exception as exc:
                    self._log("close_failed", error=repr(exc))
                if self._stop_event.wait(delay):
                    return
                delay = min(self._retry_max_s, 2 * delay)
                try:
                    sensor.connect(self._port_name, self._baud)
                except Exception as exc:
                    fault = f"打开串口失败：{exc!r}"
                    continue
                self.link_status = f"第 {attempt} 次重连，串口已打开，等待有效重量帧"
                healthy_since = None
                last_frame = time.perf_counter()
                fault = ""
                continue

            try:
                raws = sensor.poll()
            except Exception as exc:
                fault = f"采集异常：{exc!r}"
                continue
            now = time.perf_counter()
            if raws is None:
                silence = now - last_frame
                if silence >= self._no_frame_s:
                    fault = (
                        f"{silence:.1f} 秒无有效重量帧，超时 {sensor.timeouts}，"
                        f"错帧 {sensor.protocol_errors}，{sensor.error or '无响应'}"
                    )
                    continue
                # 传输中让出 CPU，避免无字节时持续查询 Windows 串口。
                time.sleep(max(0.00025, min(sensor.next_poll_delay(), 0.002)))
                continue

            if self._stop_event.is_set():
                return
            last_frame = now
            if healthy_since is None:
                healthy_since = now
                if attempt:
                    self._reconnects += 1
                self._log(
                    "streaming",
                    attempt=attempt,
                    recoveries=self._reconnects,
                    **getattr(sensor, "link_stats", dict)(),
                )
                self.link_status = ""
                attempt = 0
            elif delay != self._retry_initial_s and now - healthy_since >= 3.0:
                delay = self._retry_initial_s
            try:
                self._win._tension_feed(raws)
                last_feed_error = None
            except Exception as exc:
                # 与串口故障分开记录，避免数据处理异常被静默丢掉。
                error = repr(exc)
                if error != last_feed_error:
                    self._log("feed_error", error=error)
                    last_feed_error = error

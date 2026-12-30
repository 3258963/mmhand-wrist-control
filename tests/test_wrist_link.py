"""主机收帧、时间戳、界面与控制快照的离线回归，所有串口都是内存对象。"""

import io
import math
import queue
import struct
import time

import pytest
import serial
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

import wrist.hardware.p4.generated_upper_protocol as generated_upper_protocol
import wrist.hardware.p4.transport as transport
import wrist.recording.export as exports
import wrist.settings as settings
import wrist.ui.plot as plot
import wrist.ui.window as scope
from wrist.feedback.link import WristRxFeedback


def angles(value):
    return struct.pack(">30i", *([value] * 30))


def encoder(value):
    return struct.pack(">21H", *([value] * 21))


def status(state=6):
    data = bytearray(84)
    data[:4] = bytes((state, 1, 1, 1))
    struct.pack_into(">I", data, 17, 7 << 27)
    struct.pack_into(">II", data, 26, 7 << 27, 3 << 16)
    return data


def packet(typ, body, stamp):
    return (
        bytes((generated_upper_protocol.PROTOCOL_HEADER, len(body) + 6, typ))
        + body
        + struct.pack(">IB", stamp, generated_upper_protocol.PROTOCOL_TAIL)
    )


def test_partial_and_combined_serial_reads_with_original_p4_time(monkeypatch):
    rx = transport.SerialRxThread("MEM", queue.Queue())
    stream = (
        packet(generated_upper_protocol.PACKET_TYPE_SERVO_ANGLE, angles(21), 0xFFFFFFFF)
        + packet(generated_upper_protocol.PACKET_TYPE_SERVO_ANGLE, angles(-12), 0)
        + packet(generated_upper_protocol.PACKET_TYPE_ENCODER_RAW, encoder(300), 7)
        + packet(generated_upper_protocol.PACKET_TYPE_SERVO_TELEM, bytes(240), 8)
        + packet(generated_upper_protocol.PACKET_TYPE_SYSTEM_STATUS, status(), 9)
    )

    class Port(io.BytesIO):
        sizes = []

        @property
        def in_waiting(self):
            return len(stream) - self.tell() if self.tell() else 0

        def read(self, count):
            self.sizes.append(count)
            data = super().read(count)
            if self.tell() == len(stream):
                rx.stop_event.set()
            return data

    port = Port(stream)

    def open_memory(**kw):
        assert kw["timeout"] == 0.002
        assert kw["write_timeout"] == settings.SERIAL_WRITE_TIMEOUT_S == 0.05
        return port

    monkeypatch.setattr(serial, "Serial", open_memory)
    rx.run()
    assert not rx.error and port.closed and port.sizes == [1, len(stream) - 1]
    live = rx.feedback
    fb = live.snapshot(None, control=True)
    assert fb.motor_error((27, 28, 29)) is None and fb.pose_error() is None
    assert fb.abs_all == (-12,) * 30
    assert fb.abs_p4_ms == 0 and fb.enc_p4_ms == 7
    assert fb.abs_seq == 2 and fb.enc_seq == 1
    assert fb.encoder[0][0] == fb.motor[0][0] == fb.speed[0][0]
    live.snapshot(None, control=True)
    rates = live.report()
    assert rates["read_n"] == 2 and rates["rx_bytes"] == len(stream)
    assert rates["abs_hz"] == pytest.approx(2 * rates["abs_batch_hz"], abs=0.2)
    assert rates["used_abs_hz"] == rates["abs_batch_hz"]
    assert live.report()["abs_hz"] == 0


def test_reconnect_starts_empty_and_views_are_immutable():
    live = WristRxFeedback()
    now = time.perf_counter()
    live.position(now, [17] * 30, 7)
    info = {"state": 6}
    live.status(now, info)
    f = live.snapshot(None)
    info["state"] = 0
    live.position(now + 0.01, [42] * 30, 17)
    assert f.abs_all == (17,) * 30 and f.status["state"] == 6
    with pytest.raises(TypeError):
        f.status["state"] = 0
    empty = WristRxFeedback().snapshot(None)
    assert not empty.abs_all and math.isnan(empty.motor[0][0])
    assert empty.motor_error((27, 28, 29))


@pytest.fixture
def window(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {})
    monkeypatch.setattr(scope.ScopeWindow, "_list_ports", staticmethod(lambda: []))
    monkeypatch.setattr(scope.ScopeWindow, "_save_layout", lambda *args: None)
    monkeypatch.setattr(scope.ScopeWindow, "_safety", lambda *args, **kw: None)
    w = scope.ScopeWindow(default_port="MEM")
    w.t0 = time.perf_counter() - 1.0
    w.rx_thread = transport.SerialRxThread("MEM", w.rx_queue)
    w.rx_thread.feedback = WristRxFeedback()
    w.rx_thread.serial = io.BytesIO()
    w.connected = True
    yield w
    w.connected = False
    w.rx_thread = None
    w.close()
    app.processEvents()


def test_ui_stall_does_not_age_rx_and_queue_cannot_rejuvenate_old_samples(window):
    w = window
    rx = w.rx_thread
    now = time.perf_counter()
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_SYSTEM_STATUS, status(), now)
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_SERVO_ANGLE, angles(21), now - 0.2)
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_ENCODER_RAW, encoder(16382), now - 0.2)
    w._drain_queue()
    stale = w._capture_feedback()
    assert stale.motor_error((27, 28, 29)) and stale.pose_error()
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_SERVO_ANGLE, angles(41), now, 123)
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_ENCODER_RAW, encoder(3), now, 124)
    assert w.last_servo_abs_all[27] == 21
    current = w._capture_feedback(control=True)
    assert current.motor_error((27, 28, 29)) is None and current.pose_error() is None
    assert current.motor[0] == (now, 41) and current.encoder[0][2] == 16387
    w._drain_queue()
    assert w._capture_feedback().encoder == current.encoder
    assert w._enc_filt_raw[16] == current.encoder[0][2]
    w._clear_buffers()
    assert w._capture_feedback().motor == current.motor
    w.channels["m27_abs"].buf.append(1.0, 9999)
    rx.feedback = WristRxFeedback()
    assert w._capture_feedback().motor_error((27, 28, 29))


def test_fault_preempts_pending_motion_even_if_gui_has_not_run(window):
    rx = window.rx_thread
    pending = rx.send_motion(b"old", rx.motion_epoch)
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_ENCODER_RAW, encoder(0x7FFF))
    assert window._capture_feedback().encoder[0][2] is None
    assert pending.record.result == -2
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_ENCODER_RAW, encoder(42))
    assert window._capture_feedback().encoder[0][2] == 42
    pending = rx.send_motion(b"next", rx.motion_epoch)
    rx._dispatch(generated_upper_protocol.PACKET_TYPE_SYSTEM_STATUS, status(0))
    assert "不可控" in window._capture_feedback().motor_error((27, 28, 29))
    assert pending.record.result == -2
    rx._drain_tx()
    assert rx.serial.getvalue() == b""


def test_plot_dirty_coalesces_preset_and_group(window, monkeypatch):
    w = window
    updates = []
    monkeypatch.setattr(w, "_update_plot", lambda: updates.append(1))
    w.preset_combo.setCurrentText("腕部调试")
    w.preset_combo.setCurrentText("腕部磁编 raw")
    assert not updates and w._plot_dirty
    w._plot_tick()
    w._plot_tick()
    assert len(updates) == 1
    assert sum(ch.curve is not None for ch in w.channels.values()) == 2
    w._update_status()
    assert w._link_rates["plot_lines"] == 2
    # 先选腕部调试的 23 条，再取消其中 21 条非磁编曲线。
    assert w._link_rates["plot_changes"] == 23 + 21
    assert w._link_rates["first_plot_change_s"] > 0
    w.channels["enc_raw_16"].tree_item.parent().setCheckState(0, Qt.Unchecked)
    assert len(updates) == 1
    w._plot_tick()
    assert len(updates) == 2
    assert not any(ch.curve is not None for ch in w.channels.values())
    w._update_status()
    assert w._link_rates["plot_changes"] == 2
    assert w._link_rates["plot_lines"] == 0


def test_no_ui_write_count_for_merged_or_expired_tickets(window):
    rx = window.rx_thread
    old = rx.send_motion(b"old", 0)
    new = rx.send_motion(b"new", 0)
    rx._drain_tx()
    window._update_status()
    rates = window._link_rates
    assert rates["motion_tx_hz"] > 0 and "运动写出" in window.rate_label.text()
    assert old.record.result == -1 and new.record.result == 2
    expired = rx.send_motion(b"expired", 0, time.perf_counter() - 1.0)
    rx._drain_tx()
    assert expired.record.result == -3 and rx.feedback.report()["motion_tx_hz"] == 0
    assert rx.serial.getvalue() == b"new"


def test_feedback_wait_has_a_deadline_and_counts_distinct_sources():
    live = WristRxFeedback()
    now = time.perf_counter()
    assert not live.wait_position(0, now)
    live.position(now, [1] * 30, 123)
    live.encoder(now, [2] * 21, 456)
    assert live.wait_position(0, now)
    assert not live.wait_position(1, now)
    for stamp in [now, now, now + 0.001]:
        live.snapshot((stamp, (3.0, 1.0, 1.0)), control=True)
    r = live.report()
    assert r["used_abs_hz"] == r["used_enc_hz"]
    assert r["used_tension_hz"] == pytest.approx(2 * r["used_enc_hz"], abs=0.2)


def test_pose_and_target_use_their_own_clock(window):
    w = window
    w._latest_t = 0.05
    w._cl_mode = "impedance"
    w.cl_enabled = True
    w._pose_command = (w.t0 + 0.85, 2.0, 1.0, None)
    for j in (16, 17):
        w.angle_baseline[j] = w._axis_deg(j, 1000)
    w.rx_thread._dispatch(
        generated_upper_protocol.PACKET_TYPE_ENCODER_RAW, encoder(1000), w.t0 + 0.8
    )
    for _ in range(2):
        w._update_tables()
    for name, stamp in (
        ("pose_roll", 0.8),
        ("pose_pitch", 0.8),
        ("pose_roll_tgt", 0.85),
        ("pose_pitch_tgt", 0.85),
    ):
        buf = w.channels[name].buf
        assert buf.count == 1
        assert buf.last_sample()[0] == pytest.approx(stamp)
    w.cl_enabled = False


def test_ring_window_matches_reference_and_returns_independent_arrays():
    buf = plot.RingBuffer(7)
    history = []
    for i, stamp in enumerate([0, 1, 2, 3, 3, 4, 6, 7, 8, 9, 8.5, 10, 12, 13, 14, 15, 15, 16, 17]):
        history = (history + [(stamp, i)])[-7:]
        buf.append(stamp, i)
        for width in (0, 1, 2, 6, 100):
            t, v = buf.series(width)
            assert list(zip(t, v)) == [pair for pair in history if pair[0] >= stamp - width]
            v[:] = 99
            assert buf.last() == i
    buf.clear()
    assert not len(buf.series(2)[0])

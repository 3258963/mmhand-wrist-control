"""双上限与直停回归。全部下行只写内存，禁止操作实机。"""

import io
import math
import time
from concurrent.futures import ThreadPoolExecutor

import pytest
import serial
from conftest import fresh_wrist_feedback
from PySide6.QtWidgets import QApplication

import wrist.geometry.model as geometry
import wrist.hardware.p4.generated_upper_protocol as generated_upper_protocol
import wrist.hardware.p4.protocol as protocol
import wrist.hardware.p4.transport as transport
import wrist.recording.export as exports
import wrist.ui.window as scope
from wrist.feedback.limits import TensionLimits


@pytest.fixture
def win(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {})
    monkeypatch.setattr(exports, "save_layout_json", lambda _: True)
    w = scope.ScopeWindow(default_port="MEM")
    w.rx_thread = transport.SerialRxThread("MEM", w.rx_queue)
    w.rx_thread.serial = io.BytesIO()
    w.rx_thread.join = lambda **kw: None
    w.connected = w.armed = w.cl_enabled = True
    w._cl_mode = "impedance"
    w._motor_origin = {27: 1020, 28: 2000, 29: 3000}
    w.targets = dict(w._motor_origin)
    w._force_base = list(w.targets.values())
    w._cl_active_mask = 7 << 27
    w._motion_epoch = 0
    for j in (16, 17):
        w._enc_filt_raw[j] = 1000
        w.angle_baseline[j] = w._axis_deg(j, 1000)
    fresh_wrist_feedback(w)
    for key, value in dict(
        fmax_f=50,
        f_work=20,
        f_min=0.2,
        preload=5,
        k_roll=30,
        k_pitch=3,
        roll_tgt=15,
        max_step_f=500,
    ).items():
        w.cl_edits[key].setText(str(value))
    w._tension_last = (time.perf_counter(), (3.0, 1.0, 1.0))
    w._refresh_cl_param_cache()
    yield w
    w._drain_ui_queue()
    w.cl_enabled = w.connected = w.armed = False
    w.rx_thread = None
    w.close()
    app.processEvents()


def worker(fn, *args):
    with ThreadPoolExecutor(1) as pool:
        return pool.submit(fn, *args).result()


def test_legacy_limit_preserves_headroom_and_stricter_saved_guard(win, monkeypatch):
    assert TensionLimits.parse("0.5", "", "50") == TensionLimits(0.5, 49, 50)
    assert TensionLimits.parse(".1", "", "8").working == pytest.approx(7.2)
    win.cl_enabled = False
    win.cl_edits["f_work"].clear()
    monkeypatch.setattr(
        exports,
        "load_layout_json",
        lambda: {
            "cl_params": {"fmax_f": "50"},
            "cl_mode": "impedance",
            "tension_guard": {"f_max": "8", "f_min": ".1"},
        },
    )
    win._load_layout()
    assert win._force_fmax() == 8 and win._effective_flimits()[1] == pytest.approx(7.2)
    win.cl_edits["f_work"].setText("6")
    assert win._effective_flimits()[1] == 6 and win._force_fmax() == 8


@pytest.mark.parametrize(
    "work,stop",
    [
        ("nan", "50"),
        ("1", "inf"),
        ("10", "10"),
        ("11", "10"),
        (".1", "10"),
        ("1", ""),
        ("4", "201"),
    ],
)
def test_reject_invalid_pair(work, stop):
    with pytest.raises(ValueError):
        TensionLimits.parse(".1", work, stop)


@pytest.mark.parametrize(
    "mode", ["position", "c1_position", "tension", "tight", "force", "impedance"]
)
def test_sample_preempts_hold_and_motion_without_gui(win, mode):
    win._cl_mode = mode
    win._refresh_cl_param_cache()
    rx = win.rx_thread
    assert rx.send_hold(b"stale hold", time.perf_counter() + 1)
    assert rx.send(b"normal")
    ticket = rx.send_motion(b"old", rx.motion_epoch)
    worker(win._on_tension_sample, math.nan, 2.0, 50.01)
    worker(win._on_tension_sample, 3.0, 1.0, 1.0)
    assert rx.block_normal and ticket.record.result == -2
    assert not rx.send(b"more") and rx.send_motion(b"more", rx.motion_epoch) is None
    rx._drain_tx()
    assert rx.serial.getvalue() == protocol.build_stop_cmd()
    assert "C3" in win._cl_stop_request and win._lease_blocked
    win._drain_ui_queue()
    assert not win.cl_enabled and not win.armed and win.estop_latched
    assert win._start_cl_gate_reason()
    win._drain_queue()
    assert "已写出" in win.ctrl_status.text()


def test_limits_apply_to_allocation_and_output_without_stopping_on_overshoot(win):
    win._on_tension_sample(20.4, 1.0, 1.0)
    worker(win._cl_tick)
    assert win.cl_enabled and win._cl_stop_request is None
    assert max(win._f_d_last) <= 20 + 1e-8 and min(win._f_d_last) >= 0.2 - 1e-8
    sign = win._force_trim_sign()[0]
    win._on_tension_sample(50.0, 1.0, 1.0)
    assert win._apply_force_step([sign * 15, 0, 0], 500)
    assert win.targets[27] == 1020
    assert win._apply_force_step([-sign * 15, 0, 0], 500)
    assert win.targets[27] == 1020 - sign * 15 and win.cl_enabled
    win._on_tension_sample(50.001, 1.0, 1.0)
    assert win.estop_latched and not win.cl_enabled


def test_tension_target_and_tight_sample_use_separate_limits(win):
    win._cl_mode = "tension"
    win.cl_edits["f1_tgt"].setText("42")
    p = win._tension_params()
    assert p.f_target[0] == 20 and p.f_max == 50
    for mode in ("tension", "tight"):
        win._cl_mode = mode
        win._refresh_cl_param_cache()
        win._on_tension_sample(24.0, 1.0, 1.0)
        worker(win._cl_tick)
        assert win._cl_stop_request is None
        win.rx_thread._drain_tx()


def test_overload_requires_manual_enable_and_new_valid_feedback(win, monkeypatch):
    win._on_tension_sample(51.0, 1.0, 1.0)
    assert win._enable_tension_reason()
    win._on_tension_sample(24.0, 1.0, 1.0)
    assert win._enable_tension_reason()
    win._on_tension_sample(3.0, 1.0, 1.0)
    assert not win._enable_tension_reason()
    messages = []
    monkeypatch.setattr(win, "_reject", lambda *a, **kw: messages.append(a))
    win._toggle_closed_loop()
    assert messages and win._lease_blocked and not win._want_closed_loop
    win._on_reset()
    assert win._lease_blocked and win._protect_trip
    win.rx_thread._drain_tx()
    win._on_enable_direct()
    assert not win._lease_blocked and win._enable_delay.isActive()
    assert not win.cl_enabled and not win.armed and not win._want_closed_loop
    assert win._start_cl_gate_reason()
    win._enable_delay.stop()
    win._finish_enable_start()
    win._status_rx_at = time.perf_counter()
    win.status_info["state"] = protocol.SYSTEM_STATE_RUN_DIRECT
    win._on_admit_poll()
    assert win.armed and not win.cl_enabled and win._protect_trip is None


def test_hold_is_written_once_before_gui_and_stop_wins(win):
    rx = win.rx_thread
    worker(win._stop_closed_loop, "一般故障")
    assert rx.tx_priority.qsize() == 1
    rx._drain_tx()
    expected = protocol.build_motor_pos_abs_cmd(win.last_servo_abs_all)
    assert rx.serial.getvalue() == expected
    win._drain_ui_queue()
    rx._drain_tx()
    assert rx.serial.getvalue() == expected


def test_failed_stop_is_never_reported_as_sent(win):
    win.rx_thread.stop_event.set()
    win._on_stop()
    assert "未入队" in win.ctrl_status.text() and win._lease_blocked
    assert win.rx_thread.tx_priority.empty()


def test_write_timeout_reports_unknown(win):
    class TimeoutPort:
        def write(self, data):
            raise serial.SerialTimeoutException("timeout")

    rx = win.rx_thread
    rx.serial = TimeoutPort()
    win._on_stop()
    rx._drain_tx()
    assert rx.stop_event.is_set() and rx.block_normal
    win._drain_queue()
    assert "状态未知" in win.ctrl_status.text() and not win.connected


def test_ack_uses_firmware_byte_order_and_rejection_is_not_lost(win):
    rx = win.rx_thread
    for status in (0, 4):
        rx._dispatch(generated_upper_protocol.PACKET_TYPE_PROTO_ACK, bytes((0xD3, 6, status)))
    win._drain_queue()
    assert "数据非法" in win.ctrl_status.text()
    win._on_stop()
    rx._drain_tx()
    rx._dispatch(
        generated_upper_protocol.PACKET_TYPE_PROTO_ACK,
        bytes((generated_upper_protocol.CMD_STOP, 6, 2)),
    )
    win._drain_queue()
    assert "设备排队" in win.ctrl_status.text() and "未确认" in win.ctrl_status.text()


def test_stop_ack_before_delayed_ui_cleanup_is_preserved(win):
    rx = win.rx_thread
    worker(win._on_tension_sample, 50.1, 2.0, 3.0)
    rx._drain_tx()
    rx._dispatch(
        generated_upper_protocol.PACKET_TYPE_PROTO_ACK,
        bytes((generated_upper_protocol.CMD_STOP, 6, 2)),
    )
    win._drain_queue()
    win._drain_ui_queue()
    assert "设备排队" in win.ctrl_status.text() and "未确认" in win.ctrl_status.text()


def test_start_gate_distinguishes_stop_from_working_limit(win):
    win.cl_enabled = False
    win._on_tension_sample(50.0, 1.0, 1.0)
    assert "工作上限" in win._start_cl_gate_reason()
    win._on_tension_sample(50.01, 1.0, 1.0)
    assert "直停上限" in win._start_cl_gate_reason()


def test_start_frame_is_measured_and_not_replaced_until_written(win):
    win._force_need_send = True
    worker(win._cl_tick)
    entry = win.rx_thread._motion
    assert entry[0] == protocol.build_motor_pos_abs_cmd(win.last_servo_abs_all)
    worker(win._cl_tick)
    assert win.rx_thread._motion is entry
    win.rx_thread._drain_tx()
    worker(win._cl_tick)
    assert win._cl_stop_request is None and win.targets != win._motor_origin


def test_measured_pose_gate_and_runtime_match(win):
    win.angle_baseline[16] += 25.3
    win.angle_baseline[17] += 10.5
    assert win._start_cl_gate_reason() is None
    worker(win._cl_tick)
    assert win._cl_stop_request is None
    win.angle_baseline[16] += 40.0
    assert "行程越界" in win._start_cl_gate_reason()
    worker(win._cl_tick)
    assert "行程越界" in win._cl_stop_request


def test_guard_and_allocator_share_measured_geometry(win, monkeypatch):
    import wrist.feedback.tension as wrist_tension

    pose = (-25.3, -10.5)
    pair = win._force_geo(*pose)
    assert pair is not None and not pair[0].angle_in_range

    def reject_second_evaluation(*a, **k):
        pytest.fail("张力监测重复计算几何")

    monkeypatch.setattr(wrist_tension, "wrist_eval", reject_second_evaluation)
    ev, _ = win._tension_guard(*pose)
    assert ev.preload_n == pytest.approx(sum(f * n for f, n in zip(win._tension_last[1], pair[1])))
    assert win._force_params_v2(*pose).r_m == pair[0].r_m


def test_invalid_geometry_and_overload_have_distinct_actions(win, monkeypatch):
    monkeypatch.setattr(
        geometry, "wrist_eval", lambda *a: type("Invalid", (), {"math_valid": False})()
    )
    worker(win._cl_tick)
    assert "几何模型无效" in win._cl_stop_request
    worker(win._on_tension_sample, 51.0, 2.0, 3.0)
    win.rx_thread._drain_tx()
    assert win.rx_thread.serial.getvalue() == protocol.build_stop_cmd()
    assert "张力过载" in win._cl_stop_request


def test_geometry_reasons_and_bad_preload(win, monkeypatch):
    original = geometry.positive_null_direction
    monkeypatch.setattr(geometry, "positive_null_direction", lambda *a, **kw: None)
    assert "无全正" in win._start_cl_gate_reason()
    monkeypatch.setattr(geometry, "positive_null_direction", lambda *a, **kw: (0.01, 0.7, 0.7))
    assert "病态" in win._start_cl_gate_reason()
    monkeypatch.setattr(geometry, "positive_null_direction", original)
    win.cl_edits["preload"].setText("100")
    assert "预紧无解" in win._start_cl_gate_reason()

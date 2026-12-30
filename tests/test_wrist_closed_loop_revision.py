"""离线闭环回归，所有命令交给内存串口。"""

import io
import math
import queue
import time
from concurrent.futures import ThreadPoolExecutor

import pytest
from conftest import fresh_wrist_feedback
from PySide6.QtWidgets import QApplication

import wrist.feedback.link as link
import wrist.hardware.p4.generated_upper_protocol as generated_upper_protocol
import wrist.hardware.p4.protocol as protocol
import wrist.hardware.p4.transport as transport
import wrist.recording.export as exports
import wrist.settings as settings
import wrist.tuning.impedance as tune
import wrist.ui.window as scope
from tools import wrist_offline_review as review
from wrist.control.force import (
    FORCE_OVERLOAD,
    FORCE_SENSOR_FAULT,
    IncrPiState,
    _sample_prelude,
    wrist_tension_cable_step,
)
from wrist.control.hybrid_solve import solve
from wrist.control.impedance import RateFilter
from wrist.feedback.snapshot import GenerationGuard
from wrist.feedback.tension import TENSION_OVERLOAD, TensionConfig, tension_evaluate
from wrist.geometry.model import wrist_eval


@pytest.fixture
def win(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {})
    monkeypatch.setattr(exports, "save_layout_json", lambda _: True)
    w = scope.ScopeWindow(default_port="COM_TEST")
    w.connected = w.armed = True
    w.rx_thread = transport.SerialRxThread("COM_TEST", queue.Queue())
    w.rx_thread.serial = io.BytesIO()
    w.rx_thread.join = lambda **kw: None
    w._cl_mode = "impedance"
    w._motor_origin = {27: 1020, 28: 2000, 29: 3000}
    w._force_base = list(w._motor_origin.values())
    w._cl_motor_on = frozenset(settings.SERVO_TARGETS)
    w._cl_active_mask = 0x38000000
    w.targets = dict(w._motor_origin)
    for j in (16, 17):
        w._enc_filt_raw[j] = 1000
        w.angle_baseline[j] = w._axis_deg(j, 1000)
    fresh_wrist_feedback(w)
    w._tension_last = (time.perf_counter(), [3.0, 1.0, 1.0])
    w._cl_tick_count = 0
    w._cl_param_cache = None
    w.cl_enabled = True
    w._motion_epoch = w.rx_thread.motion_epoch
    for key, value in dict(
        roll_tgt=2,
        pitch_tgt=0,
        k_roll=3,
        k_pitch=3,
        f_min=0.3,
        fmax_f=50,
        preload=3,
        kp_f="15,20,20",
        ki_f="18,18,18",
        i_term_lim="30,30,30",
        max_step_f=500,
        tau_roll=0.10,
        tau_pitch=0,
        tau_ff_r=0,
        tau_ff_p=0,
    ).items():
        w.cl_edits[key].setText(str(value))
    w._refresh_cl_param_cache()
    yield w
    w.cl_enabled = w.armed = w.connected = False
    w.rx_thread = None
    w.close()
    app.processEvents()


def worker_tick(w):
    w._refresh_cl_param_cache()
    with ThreadPoolExecutor(max_workers=1) as pool:
        pool.submit(w._cl_tick).result()
    w._drain_ui_queue()


def test_zero_step_withdraws_motor_lead(win):
    win.targets[27] = 1100
    assert win._apply_force_step([0, 0, 0], 1000)
    assert win.targets[27] == 1020
    assert win.rx_thread.tx_queue.get_nowait() == protocol.build_motor_pos_abs_cmd(
        win.last_servo_abs_all
    )


@pytest.mark.parametrize("mode", ["impedance", "force"])
@pytest.mark.parametrize("sign", [-1, 1])
def test_roll_direction_and_disable_preserves_pretension(win, mode, sign):
    win._cl_mode = mode
    win.cl_edits["roll_tgt"].setText(str(sign * 2))
    win.cl_edits["tau_roll"].setText(str(sign * 0.1))
    assert win._start_cl_gate_reason() is None
    worker_tick(win)
    assert win.cl_enabled, win.ctrl_status.text()
    r = wrist_eval(0.0, 0.0).r_m
    roll = sum(x * y for x, y in zip(r[0], win._f_d_last))
    assert sign * roll < 0
    assert win._allocated_tau[0] == pytest.approx(-roll)
    win.cl_roll_check.setChecked(False)
    win._tau_trim[0] = 0.1
    win.cl_edits["tau_ki"].setText("0.5")
    win.cl_edits["tau_ff_r"].setText("0.2")
    worker_tick(win)
    assert win._allocated_tau[0] == 0
    assert min(win._f_d_last) >= 0.3 - 1e-8
    assert sum(x * y for x, y in zip(r[0], win._f_d_last)) == pytest.approx(0, abs=1e-9)


@pytest.mark.parametrize("mode", ["force", "impedance", "tight", "tension", "c1_position"])
def test_stale_force_stops_and_never_restarts(win, mode):
    win._cl_mode = mode
    win._tension_last = (time.perf_counter() - 0.120, [1.0, 2.0, 3.0])
    worker_tick(win)
    assert not win.cl_enabled
    win.rx_thread._drain_tx()
    assert win.rx_thread.serial.getvalue() == protocol.build_motor_pos_abs_cmd(
        win.last_servo_abs_all
    )
    win._on_tension_sample(3.0, 1.0, 1.0)
    assert not win.cl_enabled and not win._want_closed_loop


def test_position_degrades_and_keeps_guard_on_other_channels(win):
    win._cl_mode = "position"
    win._tension_last = None
    worker_tick(win)
    assert win.cl_enabled and not win.cl_tension_warning.isHidden()
    win._on_tension_sample(-0.1, 2.0, 77.7)
    assert not win.cl_enabled and win.estop_latched
    win.rx_thread._drain_tx()
    assert win.rx_thread.serial.getvalue() == protocol.build_stop_cmd()


def test_abs_fault_cancels_motion_and_lease(win):
    rx = win.rx_thread
    rx.send_motion(b"old", win._motion_epoch)
    rx.send(b"heartbeat")
    win.channels["m28_abs"].buf.append(-0.2, 1234)
    worker_tick(win)
    assert not win.cl_enabled and win._lease_blocked and not win.armed
    win._send_heartbeat()
    rx._drain_tx()
    assert rx.serial.getvalue() == b""
    assert not rx.send(b"ordinary")
    assert rx.send(protocol.build_stop_cmd(), priority=True)


def test_bad_params_and_changed_scope(win):
    win.cl_edits["fmax_f"].setText("NaN")
    assert win._start_cl_gate_reason()
    win.cl_edits["fmax_f"].setText("50")
    win.cl_edits["kp_f"].setText("2,3,44000")
    assert win._start_cl_gate_reason()
    win.cl_edits["kp_f"].setText("2,3,4")
    win.status_info["active_motor_mask"] &= ~(1 << 28)
    worker_tick(win)
    assert not win.cl_enabled and win._lease_blocked


def test_tight_per_cable_and_ack(win):
    win._cl_mode = "tight"
    win.cl_edits["preload"].setText("10")
    win.cl_edits["kp_f"].setText("3,6,9")
    win._tension_last = (time.perf_counter(), [1.0, 1.0, 1.0])
    worker_tick(win)
    assert win.cl_enabled, win.ctrl_status.text()
    st = win._tension_state
    p, issue = win._tight_params(0.0, 0.0)
    assert issue is None
    targets = win._tight_f_target(p)
    assert st.p_counts == pytest.approx([(t - 1) * k for t, k in zip(targets, (3, 6, 9))])
    assert st.integ == [0.0, 0.0, 0.0]
    win.rx_thread._drain_tx()
    worker_tick(win)
    assert any(st.integ)


def test_rollback_if_send_failed(win, monkeypatch):
    monkeypatch.setattr(win, "_send_motor_batch", lambda outs: False)
    worker_tick(win)
    assert not win.cl_enabled and win._force_state.integ == [0.0, 0.0, 0.0]


def test_generation_does_not_trip_on_wrap_but_detects_stall():
    guard = GenerationGuard()

    def check(a, b, t):
        return guard.check(dict(applied_generation=a, pending_generation=b), t)

    assert not check(0xFFFFFFFF, 0, 1.0)
    assert not check(0, 1, 1.1)
    assert check(0, 2, 1.5)
    assert check(0xFFFFFFFF, 1, 1.6)


def test_rate_duplicate_wrap_gap_and_reset():
    rate = RateFilter(0, dt_max=0.15)
    assert rate.update(179.0, 0.0, 1.0) == (0.0, 0.0)
    assert rate.update(-179.0, 0.0, 1.08) == pytest.approx((25.0, 0.0))
    assert rate.update(-179.0, 0.0, 1.08) == pytest.approx((25.0, 0.0))
    assert rate.update(-160.0, 0.0, 1.3) == (0.0, 0.0)


def test_serial_latest_only_and_encoder_sentinel():
    rx = transport.SerialRxThread("COM_TEST", queue.Queue())
    rx.serial = io.BytesIO()
    a = rx.send_motion(b"old", 0)
    b = rx.send_motion(b"new", 0)
    rx._drain_tx()
    assert not a.is_set() and b.is_set() and rx.serial.getvalue() == b"new"
    rx.cancel_motion()
    assert rx.send_motion(b"too late", 0) is None
    rx._dispatch(
        generated_upper_protocol.PACKET_TYPE_ENCODER_RAW, b"\x7f\xff" * protocol.ENCODER_COUNT
    )
    assert math.isnan(rx.out_queue.get_nowait()[2][16])


def test_overload_survives_bad_other_channel():
    for bad in (-0.1, -3.0, math.nan):
        f = [bad, 2.0, 77.7]
        ev = tension_evaluate(f, 1.0, TensionConfig(0.3, 30.0), 0.0, 0.0)
        assert ev.flags & TENSION_OVERLOAD and ev.overload[2]
        assert _sample_prelude(f, 1.0, 0.01, 30.0)[1] == FORCE_OVERLOAD
    assert _sample_prelude([-3.0, 1.0, 1.0], 1.0, 0.01, 30.0)[1] == FORCE_SENSOR_FAULT


def test_travel_freeze_and_hybrid_intersection():
    st = IncrPiState()
    wrist_tension_cable_step(st, 0, 1.0, kp=10.0, ki=10.0, dt=0.01, max_step=100, i_term_lim=5)
    st.apply_travel_limit(0, -2, -1)
    assert st.integ[0] == 0 and st.saturated[0]
    assert not solve(wrist_eval(0.0, 0.0).r_m, 8.0, 8.0, 26.0).feasible


@pytest.mark.parametrize("stage, sign", [(1, 1), (3, -1)])
def test_overshoot_sign_and_intentional_scaling(stage, sign):
    data = dict(
        stage=[stage] * 30,
        t_s=list(range(30)),
        alpha=[0.8] * 30,
        alpha_cap=[0.8] * 30,
        roll_deg=[0.0, sign * 6.25] + [sign * 5.0] * 28,
        pitch_deg=[0.0] * 30,
    )
    row = tune.metrics(data, 3.0, 3.0)[0]["axes"][0]
    assert row["os_pct"] == pytest.approx(25.0)
    assert row["physical_alpha_min"] == 1.0


def test_original_allocation_preserved():
    f, alpha = review.replay(True)
    assert f == pytest.approx([49.0, 9.115, 0.3], abs=0.001)
    assert alpha == pytest.approx(0.4585, abs=0.0001)
    assert review.replay(False)[0][0] == pytest.approx(49.0)


def test_legacy_layout_migration_and_axis_visibility(win, monkeypatch):
    win.cl_enabled = False
    saved = {
        "cl_params": {"roll_tau_sign": "+1", "tau_roll": ".2", "tau_pitch": ".1"},
        "cl_ff_on": False,
        "cl_roll_on": False,
        "cl_mode": "force",
    }
    monkeypatch.setattr(exports, "load_layout_json", lambda: saved)
    win._load_layout()
    assert win._legacy_roll_tau_sign == "+1"
    assert all(float(win.cl_edits[k].text()) == 0 for k in ("tau_roll", "tau_pitch"))
    assert not win.cl_ff_check.isChecked()
    assert not win.cl_roll_check.isChecked()
    win._cl_mode = "force"
    win._apply_cl_mode_visibility()
    assert win._cl_tgt_row_w.isHidden()
    assert not win.cl_roll_check.isHidden() and not win.cl_pitch_check.isHidden()
    win.cl_edits["tau_roll"].setText(".08")
    monkeypatch.setattr(exports, "save_layout_json", saved.update)
    with monkeypatch.context() as env:
        env.delenv("QT_QPA_PLATFORM", raising=False)
        win._save_layout()
    assert saved["cl_sign_version"] == 2 and saved["cl_ff_on"] is False
    win._load_layout()
    assert float(win.cl_edits["tau_roll"].text()) == 0.08


def test_expired_command_blocks_renewal(win):
    rx = win.rx_thread
    ticket = rx.send_motion(b"expired", 0, time.perf_counter() - 1)
    rx._drain_tx()
    assert rx.serial.getvalue() == b"" and not ticket.is_set()
    event = rx.out_queue.get_nowait()
    assert event[0] == "motion_expired" and rx.block_normal
    win.rx_queue.put(event)
    win._drain_queue()
    assert win._lease_blocked and not win.cl_enabled and not win.armed


def test_short_write_does_not_commit_integral(win):
    class ShortWrite:
        def write(self, data):
            return len(data) - 1

    rx = win.rx_thread
    rx.serial = ShortWrite()
    worker_tick(win)
    assert any(win._last_ticket[1])
    rx._drain_tx()
    assert not win._last_ticket[0].is_set()
    assert rx.block_normal and rx.stop_event.is_set()
    assert rx.out_queue.get_nowait()[0] == "error"
    assert win._force_state.integ == [0.0, 0.0, 0.0]


def test_intentional_cap_still_allows_tau_integral_and_diagnostics(win, monkeypatch):
    win._cl_mode = "force"
    win.cl_edits["tau_ki"].setText("1")
    win.cl_edits["alpha_cap"].setText(".8")
    win._cl_tick_count = 4
    worker_tick(win)
    assert win._allocated_tau == pytest.approx((0.08, 0.0))
    assert not win._alpha_limited
    assert win._last_ticket[4][0] > 0.0
    win.rx_thread._drain_tx()
    win._cl_tick_count = 9
    worker_tick(win)
    assert win._tau_trim[0] > 0.0
    out = {}
    monkeypatch.setattr(exports, "dump_csv", lambda _, **kw: out.update(kw))
    win._export_diag_csv()
    assert len(out["header"]) == len(out["columns"])
    cols = dict(zip(out["header"], out["columns"]))
    assert cols["request_r_mNm"][0] == pytest.approx(100.0)
    assert cols["allocated_r_mNm"][0] == pytest.approx(80.0)
    assert cols["tau_r_mNm"][0] == pytest.approx(
        win._tau_meas(0.0, 0.0, [3.0, 1.0, 1.0])[0] * 1000.0
    )


def test_no_repeated_length_compensation_after_step(win):
    win._cl_mode = "force"
    win.cl_edits["ff_len"].setText("1")
    for k in ("kp_f", "ki_f", "tau_roll"):
        win.cl_edits[k].setText("0")
    initial = win._wrist_length_now()
    win._ff_len_ref = initial
    win.angle_baseline[17] -= 5.0
    worker_tick(win)
    assert win.cl_enabled, win.ctrl_status.text()
    assert win._ff_len_ref == initial
    assert max(abs(win.targets[m] - win._motor_origin[m]) for m in settings.SERVO_TARGETS) > 100
    win.rx_thread._drain_tx()
    worker_tick(win)
    assert win.cl_enabled
    assert win._ff_len_ref == pytest.approx(win._wrist_length_now())
    assert win.targets == win._motor_origin


def test_pose_cache_does_not_hide_boundary_crossing(win):
    a = win._force_geo(24.99, 0.0)
    b = win._force_geo(25.01, 0.0)
    assert a and b and a[0].angle_in_range and not b[0].angle_in_range
    assert a[1] != b[1] and win._force_geo(60.01, 0.0) is None


def test_off_axis_stage_does_not_retune_active_axis():
    cur = {"k": [3.0, 3.0], "d": [0.32, 0.1]}
    rows = [
        {"axis": 0, "axes": [{"axis": 1, "alpha_min": 0.2}]},
        {"axis": 1, "axes": [{"axis": 1, "alpha_min": 1.0, "os_pct": 5.0}]},
    ]
    new, _, conv = tune.tune(rows, cur, enabled=(False, True))
    assert new["d"] == cur["d"] and new["k"] == cur["k"] and conv


def test_saturated_reversal_no_extra_integral():
    st = IncrPiState()
    for _ in range(4):
        assert (
            wrist_tension_cable_step(
                st, 0, 46.0, kp=15.0, ki=18.0, dt=0.01, max_step=500.0, i_term_lim=30.0
            )
            == 500
        )
    assert st.integ[0] == 0.0 and st.saturated[0]
    assert (
        wrist_tension_cable_step(
            st, 0, -1.0, kp=15.0, ki=18.0, dt=0.01, max_step=500.0, i_term_lim=30.0
        )
        == -15
    )


def test_lead_warning_uses_velocity_gain_and_per_cable_limit(win, monkeypatch):
    notices = []
    monkeypatch.setattr(win, "_ctrl_status", lambda msg, **kw: notices.append(msg))
    win.cl_edits["max_step_f"].setText("100")
    win._check_cmd_authority()
    assert not notices
    win.cl_edits["max_step_f"].setText("20,500,30")
    win._check_cmd_authority()
    assert len(notices) == 1 and "4900" in notices[0]


def test_priority_hold_expires_and_estop_cancels_prior_hold():
    rx = transport.SerialRxThread("COM_TEST", queue.Queue())
    rx.serial = io.BytesIO()
    assert rx.send_hold(b"stale", time.perf_counter() - 1)
    rx._drain_tx()
    assert rx.serial.getvalue() == b"" and rx.block_normal
    assert rx.out_queue.get_nowait()[0] == "motion_expired"
    rx.block_normal = False
    assert rx.send_hold(b"hold", time.perf_counter() + 1)
    rx.drop_pending_tx()
    assert rx.send(protocol.build_stop_cmd(), priority=True)
    rx._drain_tx()
    assert rx.serial.getvalue() == protocol.build_stop_cmd()


def test_first_overload_cancels_unsent_motion(win):
    worker_tick(win)
    assert win.rx_thread._motion is not None
    win._tension_last = (time.perf_counter(), (50.1, 1.0, 1.0))
    worker_tick(win)
    win.rx_thread._drain_tx()
    assert not win.cl_enabled and not win.armed
    assert win.rx_thread.serial.getvalue() == protocol.build_stop_cmd()
    win._tension_last = (time.perf_counter(), (3.0, 1.0, 1.0))
    assert win._lease_blocked and win._start_cl_gate_reason()
    assert not win.rx_thread.send(b"motion")


def test_position_per_cable_lead_limits(win):
    win._cl_mode = "position"
    win.cl_edits["pitch_tgt"].setText("10")
    win.cl_edits["max_step_f"].setText("4,7,9")
    worker_tick(win)
    assert win.cl_enabled
    assert [abs(win.targets[m] - win._motor_origin[m]) for m in settings.SERVO_TARGETS] == [4, 7, 9]


def _enable_coordination(w):
    w.cl_lead_check.setChecked(True)
    for key, value in dict(
        ff_len=1, ff_response=25, ff_speed=3000, ff_reserve=20, kp_f=0, ki_f=0, tau_roll=0
    ).items():
        w.cl_edits[key].setText(str(value))


def _trace_cols(w, monkeypatch):
    kwargs = {}
    monkeypatch.setattr(exports, "dump_csv", lambda _, **kw: kwargs.update(kw))
    w._export_diag_csv()
    assert len(kwargs["header"]) == len(kwargs["columns"])
    return dict(zip(kwargs["header"], kwargs["columns"]))


@pytest.mark.parametrize("mode", ["force", "impedance"])
def test_coordination_real_output_trace_and_duplicate_frames(win, mode, monkeypatch):
    win._cl_mode = mode
    _enable_coordination(win)
    fresh_wrist_feedback(win)
    # 保持 10 ms 样本间隔，不依赖 GUI 线程睡眠精度。
    win.t0 -= 0.015
    worker_tick(win)
    win.rx_thread._drain_tx()
    assert win.cl_enabled and win.targets == win._motor_origin
    win.angle_baseline[17] -= 1.0
    for j in (16, 17):
        win.channels[f"enc_raw_{j}"].buf.append(0.01, 1000)
    worker_tick(win)
    win.rx_thread._drain_tx()
    assert win.cl_enabled
    delta = [win.targets[i] - win._motor_origin[i] for i in (27, 28, 29)]
    assert delta[0] > 0 and delta[1] < 0 and delta[2] > 0
    assert max(map(abs, delta)) <= 109
    worker_tick(win)
    win.rx_thread._drain_tx()
    assert win.targets == win._motor_origin
    cols = _trace_cols(win, monkeypatch)
    assert cols["ff_mode"] == (2, 2, 2)
    assert cols["rate_valid"] == (0, 1, 0)
    assert 0 < cols["ff_gamma"][1] < 1
    assert [cols[f"ff{i}_c"][1] for i in (1, 2, 3)] == delta
    assert all(cols[f"ff{i}_c"][-1] == 0 for i in (1, 2, 3))
    assert cols["tx_state"][1] == 2 and cols["written_s"][1] >= cols["queued_s"][1]
    assert cols["tau_error_r_Nm"][1] == pytest.approx(
        (cols["tau_r_mNm"][1] - cols["allocated_r_mNm"][1]) / 1000
    )
    assert cols["t_error_N"][1] == pytest.approx(cols["t_meas_N"][1] - cols["t_target_N"][1])


def test_model_requires_calibration_and_preload(win):
    win.cl_lead_check.setChecked(True)
    assert win._start_cl_gate_reason() is None  # beta = 0
    win.cl_edits["ff_len"].setText("1")
    assert win._start_cl_gate_reason()
    _enable_coordination(win)
    assert win._start_cl_gate_reason() is None
    win.cl_edits["ff_speed"].setText("5000")
    assert win._start_cl_gate_reason()
    win.cl_edits["ff_speed"].setText("3000")
    win._tension_last = (time.perf_counter(), (-0.67, -0.78, -0.12))
    assert "零点" in win._start_cl_gate_reason()
    win._cl_mode = "position"
    assert win._start_cl_gate_reason() is None


def test_coordination_anti_windup_and_failure_record(win, monkeypatch):
    _enable_coordination(win)
    win.cl_edits["kp_f"].setText("20")
    win.cl_edits["ki_f"].setText("18")
    win.cl_edits["ff_speed"].setText("200")
    worker_tick(win)
    assert (
        win.cl_enabled
        and max(abs(win.targets[m] - win._motor_origin[m]) for m in (27, 28, 29)) <= 9
    )
    assert win._force_state.saturated[0] and win._last_ticket[1][0] == 0.0
    win.channels["m27_abs"].buf.append(-0.2, 2500)
    worker_tick(win)
    assert not win.cl_enabled and win._lease_blocked
    cols = _trace_cols(win, monkeypatch)
    assert cols["valid_step"] == (1, 0)
    assert cols["tx_state"] == (-2, 0)
    assert cols["stop_requested"][-1] == 1
    assert cols["ff_mode"] == (2, 2)
    assert cols["ff_beta"] == (1.0, 1.0)
    assert math.isnan(cols["f1_target_N"][-1])


def test_diagnostic_csv_with_missing_feedback_and_empty_target(win, tmp_path, monkeypatch):
    import csv

    import wrist.recording.export as mmhand_scope_export

    monkeypatch.setattr(mmhand_scope_export, "EXPORT_DIR", tmp_path)
    _enable_coordination(win)
    win._force_need_send = True
    worker_tick(win)
    win.rx_thread._drain_tx()
    win._tension_last = None
    worker_tick(win)
    assert not win.cl_enabled
    win._export_diag_csv()
    with next(tmp_path.glob("diag_*.csv")).open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 2 and all(None not in row for row in rows)
    assert float(rows[0]["tx_state"]) == 2.0
    assert float(rows[1]["ff_mode"]) == 2.0 and float(rows[1]["valid_step"]) == 0.0
    assert math.isnan(float(rows[1]["m27_cmd"])) and math.isnan(float(rows[1]["tension_rx_s"]))
    assert math.isnan(float(rows[1]["ff_gamma"]))


def test_write_ticket_marks_merged_and_short_write(win):
    rx = win.rx_thread
    old = rx.send_motion(b"01", rx.motion_epoch)
    sent = rx.send_motion(b"02", rx.motion_epoch)
    rx._drain_tx()
    assert old.record.result == -1 and not old.is_set()
    assert sent.record.result == 2 and sent.is_set()
    rx.serial = type("Short", (), {"write": lambda self, data: 1})()
    err = rx.send_motion(b"03", rx.motion_epoch)
    rx._drain_tx()
    assert err.record.result == -4 and not err.is_set()


def test_first_tick_rejection_can_be_exported(win, monkeypatch):
    _enable_coordination(win)
    win._tension_last = None
    worker_tick(win)
    cols = _trace_cols(win, monkeypatch)
    assert cols["valid_step"] == (0,) and cols["tx_state"] == (0,)
    assert cols["ff_mode"] == (2,)


def test_lead_requires_reactivation_after_reload_and_stays_scoped(win, monkeypatch):
    win.cl_enabled = False
    saved = {
        "coordinated_lead": True,
        "cl_mode": "force",
        "cl_sign_version": 2,
        "cl_params": {"ff_len": ".6", "ff_response": "24", "ff_speed": "2200"},
    }
    monkeypatch.setattr(exports, "load_layout_json", lambda: saved)
    win._load_layout()
    assert win.cl_lead_check.isChecked()
    assert win.cl_edits["ff_len"].text() == "0"
    assert win.cl_edits["ff_response"].text() == "24"
    for mode in ("force", "impedance", "position", "c1_position", "tight", "tension"):
        win._cl_mode = mode
        win._apply_cl_mode_visibility()
        assert win._lead_row.isHidden() == (mode not in ("force", "impedance"))


def test_coordinated_zero_tension_stops_and_does_not_rearm(win):
    _enable_coordination(win)
    worker_tick(win)
    win._tension_last = time.perf_counter(), (3.0, 0.0, 1.0)
    worker_tick(win)
    assert not win.cl_enabled and win.rx_thread._motion is None
    win._on_tension_sample(3.0, 1.0, 1.0)
    assert not win.cl_enabled and not win._want_closed_loop


def _impedance_step(w):
    worker_tick(w)
    w.rx_thread._drain_tx()
    assert w.cl_enabled, w.ctrl_status.text()
    return tuple(w.targets[m] - w._motor_origin[m] for m in (27, 28, 29))


@pytest.mark.parametrize("axis,goal", [(0, 1.0), (1, 1.0), (0, -1.0), (1, -1.0)])
def test_impedance_only_measured_motion_feeds_length(win, axis, goal, monkeypatch):
    # 隔离几何补偿。改变目标角应产生阻抗力矩，但不能直接改变电机位置。
    for key in ("kp_f", "ki_f", "roll_tgt", "pitch_tgt"):
        win.cl_edits[key].setText("0")
    win.cl_edits["ff_len"].setText("1")
    initial = win._ff_len_ref = win._wrist_length_now()
    assert _impedance_step(win) == (0, 0, 0)
    win.cl_edits[("roll_tgt", "pitch_tgt")[axis]].setText(str(goal))
    assert _impedance_step(win) == (0, 0, 0)
    assert win._imp_tau[axis] * goal > 0

    # 实测姿态向目标反方向运动。仅根据实测绳长差补偿一次。
    win.angle_baseline[16 + axis] += goal
    q = (goal, 0.0) if axis == 0 else (0.0, -goal)
    measured = wrist_eval(*map(math.radians, q)).s_m[0]
    expected = tuple(
        k * (b - a) for k, a, b in zip(win.wrist_calib.k_counts_per_m, initial, measured)
    )
    step = _impedance_step(win)
    assert any(step) and step == tuple(map(int, expected))
    assert _impedance_step(win) == (0, 0, 0)
    cols = _trace_cols(win, monkeypatch)
    assert cols["ff_mode"] == (1,) * 4
    assert cols["ff_beta"] == (1.0,) * 4
    assert tuple(cols[f"ff{i}_c"][2] for i in (1, 2, 3)) == pytest.approx(expected)
    assert all(cols[f"ff{i}_c"][j] == 0 for i in (1, 2, 3) for j in (0, 1, 3))


@pytest.mark.parametrize("mode", [0, 1, 2])
def test_zero_impedance_gains_keep_preload_independent_of_target(win, mode, monkeypatch):
    if mode == 2:
        _enable_coordination(win)
    for key in ("k_roll", "k_pitch", "d_roll", "d_pitch", "ki_f"):
        win.cl_edits[key].setText("0")
    win.cl_edits["kp_f"].setText("12")
    win.cl_edits["ff_len"].setText("1" if mode else "0")
    win._ff_len_ref = win._wrist_length_now()
    _impedance_step(win)
    f_before = tuple(win._f_d_last)
    win.cl_edits["pitch_tgt"].setText("-8")
    win.cl_edits["roll_tgt"].setText("12")
    step = _impedance_step(win)
    assert win._imp_tau == (0.0, 0.0)
    assert tuple(win._f_d_last) == pytest.approx(f_before)
    cols = _trace_cols(win, monkeypatch)
    assert cols["t_target_N"][-1] >= 3 - 1e-8
    assert cols["ff_mode"] == (mode, mode)
    assert all(cols[f"ff{i}_c"] == (0.0, 0.0) for i in (1, 2, 3))
    assert any(step) and step == tuple(cols[f"pi{i}_motor_c"][-1] for i in (1, 2, 3))


@pytest.mark.parametrize("was_active,expected", [(True, 0.0), (False, 0.4)])
def test_legacy_impedance_layout_drops_target_gain_without_enabling_paused_ff(
    win, monkeypatch, was_active, expected
):
    win.cl_enabled = False
    saved = {
        "cl_mode": "impedance",
        "cl_sign_version": 2,
        "imp_target_ff_active": was_active,
        "cl_params": {"imp_pos_ff_gain": ".3", "ff_len": ".4"},
    }
    monkeypatch.setattr(exports, "load_layout_json", lambda: saved)
    win._load_layout()
    win._refresh_cl_param_cache()
    assert not hasattr(win, "cl_imp_pos_ff_check")
    assert "imp_pos_ff_gain" not in win.cl_edits
    settings = win._experiment_settings()
    assert "__target_ff" not in settings and "imp_pos_ff_gain" not in settings
    assert win._force_ff_gain() == expected
    win._lock_lead_settings(True)
    assert not win.cl_edits["ff_len"].isEnabled() and not win.cl_lead_check.isEnabled()
    win._lock_lead_settings(False)
    assert win.cl_edits["ff_len"].isEnabled() and win.cl_lead_check.isEnabled()
    for value in ("-1", "1.01", "NaN", "abc"):
        win.cl_edits["ff_len"].setText(value)
        assert win._parameter_error(win._lead_values())


def test_impedance_length_compensation_keeps_preload_gate(win):
    win.cl_edits["ff_len"].setText("1")
    win._tension_last = time.perf_counter(), (3.0, 0.1, 1.0)
    assert "预紧" in win._start_cl_gate_reason()
    win._tension_last = time.perf_counter(), (3.0, 1.0, 1.0)
    assert win._start_cl_gate_reason() is None


def test_live_impedance_uses_rx_without_gui_and_exports_frame_ids(win, monkeypatch):
    live = win.rx_thread.feedback = link.WristRxFeedback()
    now = time.perf_counter()
    win._tension_last = (now, (3.0, 1.0, 1.0))
    live.status(now, win.status_info)
    live.position(now, [17] * 27 + [1040, 2020, 3040], 555)
    live.encoder(now, [1000] * 21, 556)
    # 模拟 GUI 尚未取得第一帧，控制输出的其余 27 路也必须来自同一实测快照。
    win.last_servo_abs_all = None
    worker_tick(win)
    win.rx_thread._drain_tx()
    assert win.cl_enabled
    expected = [17] * 27 + [win.targets[m] for m in (27, 28, 29)]
    assert win.rx_thread.serial.getvalue() == protocol.build_motor_pos_abs_cmd(expected)
    cols = _trace_cols(win, monkeypatch)
    assert cols["m27_abs"][0] == 1040 and cols["abs_rx_seq"][0] == 1
    assert cols["abs_p4_ms"][0] == 555 and cols["enc_p4_ms"][0] == 556


def test_stale_live_feedback_cannot_use_newer_display_buffer(win):
    live = win.rx_thread.feedback = link.WristRxFeedback()
    now = time.perf_counter()
    live.status(now, win.status_info)
    live.position(now - 0.16, win.last_servo_abs_all, 555)
    live.encoder(now, [1000] * 21, 556)
    worker_tick(win)
    assert win._lease_blocked and not win.cl_enabled and not win.armed
    assert win.rx_thread.tx_priority.empty()
    live.position(time.perf_counter(), win.last_servo_abs_all, 715)
    assert not win.cl_enabled

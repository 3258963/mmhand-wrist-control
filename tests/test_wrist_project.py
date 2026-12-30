"""验证腕部项目边界、程序入口和真实界面。所有收发都在内存中完成。"""

import json
import queue
import struct
from types import SimpleNamespace

import pytest
from PySide6.QtWidgets import QApplication

from wrist.channels import ENCODER_MASK, WRIST_MASK
from wrist.hardware.p4 import generated_upper_protocol as p4
from wrist.hardware.p4 import protocol
from wrist.hardware.p4.transport import SerialRxThread
from wrist.modes import MODES
from wrist.recording import export
from wrist.ui.window import ScopeWindow
from wrist_scope import parse_args


@pytest.fixture
def window(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(export, "load_layout_json", lambda: {})
    w = ScopeWindow()
    yield w
    w.connected = False
    w.rx_thread = None
    w.close()
    app.processEvents()


def test_connect_is_explicit(window):
    assert not parse_args([]).auto_connect
    assert parse_args(["--port", "COM_TEST"]).auto_connect
    assert not parse_args(["--port", "COM_TEST", "--no-auto-connect"]).auto_connect
    assert not parse_args(["--self-check"]).auto_connect
    with pytest.raises(SystemExit):
        parse_args(["--self-check", "--port", "COM_TEST"])
    window._connect()
    assert not window.connected and window.rx_thread is None and not window.armed


def test_mode_selector_and_field_visibility(window):
    selector = window.cl_mode_combo
    panels = {
        "position": window._cl_par_row_w,
        "tension": window._cl_tension_row_w,
        "tight": window._cl_tight_row_w,
        "force": window._cl_force_row_w,
        "impedance": window._cl_imp_row_w,
        "c1_position": window._cl_c1_position_row_w,
    }
    assert [selector.itemData(i) for i in range(selector.count())] == list(panels)
    assert [mode.key for mode in MODES] == list(panels)
    for index, key in enumerate(panels):
        selector.setCurrentIndex(index)
        assert window._cl_mode == key
        assert [k for k, panel in panels.items() if not panel.isHidden()] == [key]
        assert not window.connected and not window.cl_enabled and not window.armed
    window._cl_mode = "unsupported"
    assert "未知控制模式" in window._start_cl_gate_reason()


def test_wrist_only_ui_keeps_full_input_frames(window, monkeypatch):
    monkeypatch.setattr(
        export,
        "load_layout_json",
        lambda: {
            "checked": ["enc_raw_0", "enc_raw_16", "m28_abs"],
            "cl_mode": "position",
        },
    )
    window._load_layout()
    assert (p4.ENCODER_COUNT, p4.MOTOR_COUNT) == (21, 30)
    assert {key for key in window.channels if key.startswith("enc_raw_")} == {
        "enc_raw_16",
        "enc_raw_17",
    }
    assert window.enc_table.rowCount() == 2 and window.servo_table.rowCount() == 3
    rx = window.rx_thread = SerialRxThread("MEM", window.rx_queue)
    raw = [200 + j for j in range(21)]
    rx._dispatch(p4.PACKET_TYPE_ENCODER_RAW, struct.pack(">21H", *raw))
    rx._dispatch(p4.PACKET_TYPE_SERVO_ANGLE, struct.pack(">30i", *range(30)))
    window.connected = True
    window._drain_queue()
    window.status_info["encoder_online"] = ENCODER_MASK
    window._update_tables()
    assert window.last_servo_abs_all == list(range(30))
    for row, j in enumerate((16, 17)):
        assert window.channels[f"enc_raw_{j}"].buf.last() == raw[j]
        assert window.enc_table.item(row, 0).text().startswith(f"J{j}")
        assert window.enc_table.item(row, 1).text() == str(raw[j])
        assert not window.enc_table.isRowHidden(row)


def test_motor_batch_preserves_other_channels(window):
    frames = []
    window.rx_thread = SimpleNamespace(
        tx_queue=queue.Queue(), send=lambda f: frames.append(f) or True
    )
    window.last_servo_abs_all = list(range(30))
    assert not window._motor_enabled(0)
    assert not window._send_motor_batch({0: 300, 27: 200})
    assert not window._send_motor_batch({-1: 300})
    assert not frames
    assert window._send_motor_batch({27: 30, 28: -20, 29: 50})
    (frame,) = frames
    assert frame[:3] == bytes([p4.PROTOCOL_HEADER, 122, p4.CMD_MOTOR_POS_ABS])
    assert struct.unpack(">30i", frame[3:-1]) == (*range(27), 30, -20, 50)
    assert frame[-1] == p4.PROTOCOL_TAIL


@pytest.mark.parametrize("outside", [1, 1 << 26, 1 << 30, -1])
def test_only_wrist_masks_are_accepted(outside):
    with pytest.raises(ValueError):
        protocol.build_active_scope_cmd(WRIST_MASK | outside, 0, False)
    with pytest.raises(ValueError):
        protocol.build_active_scope_cmd(WRIST_MASK, outside, False)
    with pytest.raises(ValueError):
        protocol.build_servo_reset_zero_cmd(WRIST_MASK | outside)


def test_reload_real_calibration_file(window, tmp_path, monkeypatch):
    monkeypatch.setattr(export, "EXPORT_DIR", tmp_path)
    data = dict(version=1, k_counts_per_m=[-100000, 110000, 120000], zero_offset_deg=[0.1, -0.2])
    (tmp_path / "wrist_calib.json").write_text(json.dumps(data), encoding="utf-8")
    window._load_wrist_calib()
    assert window.wrist_calib.k_counts_per_m == data["k_counts_per_m"]
    assert window.wrist_calib.zero_offset_deg == data["zero_offset_deg"]
    assert window._force_trim_sign() == [1, -1, -1]
    assert "C1" in window.cl_calib_label.text()


def test_preload_target_and_floor_share_one_input(window):
    selector = window.cl_mode_combo
    preload = window.cl_edits["preload"]
    for index, mode in enumerate(MODES):
        selector.setCurrentIndex(index)
        is_torque = mode.key in {"force", "impedance"}
        assert window._cl_preload_row_w.isHidden() == (mode.key != "tight" and not is_torque)
        assert window._cl_alloc_row_w.isHidden() == (not is_torque)
        assert window.cl_edits["ff_len"].isHidden() == (not is_torque)
        assert window._torque_bounds.isHidden() == (not is_torque)
        assert window.cl_edits["kp_neg"].isVisibleTo(window) == (mode.key == "tension")
        assert window.cl_edits["reverse_reset_n"].isVisibleTo(window) == (
            mode.key in {"tension", "tight", "force", "impedance"}
        )
        if mode.key == "tight":
            assert "目标" in window._preload_label.text() and not preload.isReadOnly()
            preload.setText("6.5")
            params, issue = window._tight_params(0.0, 0.0)
            assert issue is None and params.t_target == pytest.approx(6.5)
        if is_torque:
            assert "下限" in window._preload_label.text() and preload.text() == "6.5"
            assert window._force_params_v2(0.0, 0.0).preload_n == pytest.approx(6.5)


def test_tight_rejection_displays_geometry_bounds_without_adjusting_input(window):
    window.cl_mode_combo.setCurrentIndex(window.cl_mode_combo.findData("tight"))
    window.cl_edits["preload"].setText("1")
    before = window.ctrl_status.text()
    params, issue = window._tight_params(0.0, 0.0)
    assert params is None
    assert "t=1 N" in issue and "2.453" in issue and "30.447" in issue
    assert window.cl_edits["preload"].text() == "1" and window.ctrl_status.text() == before

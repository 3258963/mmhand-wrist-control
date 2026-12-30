"""只使用内存串口和临时目录，控制拍在独立线程手动驱动。"""

import csv
import io
import json
import os
import queue
import struct
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from conftest import fresh_wrist_feedback
from PySide6.QtWidgets import QApplication

import wrist.feedback.link as link
import wrist.hardware.p4.generated_upper_protocol as generated_upper_protocol
import wrist.hardware.p4.protocol as protocol
import wrist.hardware.p4.transport as transport
import wrist.paths as paths
import wrist.recording.experiment as exp
import wrist.recording.export as exports
import wrist.runtime.workers as workers
import wrist.settings as settings
import wrist.ui.window as scope


class ManualLoop:
    def __init__(self, *args):
        self.running = False

    def isRunning(self):
        return self.running

    def start(self):
        self.running = True

    def stop(self):
        self.running = False

    def wait(self, timeout):
        return True


@pytest.fixture
def window(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {})
    monkeypatch.setattr(exports, "save_layout_json", lambda _: True)
    monkeypatch.setattr(workers, "_ClLoopThread", ManualLoop)
    monkeypatch.setattr(settings, "EXPERIMENT_LOG_ON", True)
    monkeypatch.setattr(paths, "ROOT", tmp_path)
    monkeypatch.setattr(exp, "ROOT", tmp_path / "experiments")
    w = scope.ScopeWindow(default_port="COM_TEST")
    w.connected = w.armed = True
    w.rx_thread = transport.SerialRxThread("COM_TEST", queue.Queue())
    w.rx_thread.serial = io.BytesIO()
    w.rx_thread.join = lambda **kw: None
    w._motor_origin = {27: 1020, 28: 2000, 29: 3000}
    w.targets = dict(w._motor_origin)
    for j in (16, 17):
        w._enc_filt_raw[j] = 1000
        w.angle_baseline[j] = w._axis_deg(j, 1000)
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
        max_step_f=50,
        tau_roll=0.1,
        tau_pitch=0,
    ).items():
        w.cl_edits[key].setText(str(value))
    w._c1_position_edits["c1_pos_target"].setText("5")
    w._tension_ch_map = [1, 2, 3]
    fresh_wrist_feedback(w)
    w.rx_thread.feedback = link.WristRxFeedback()
    yield w
    w.close()
    app.processEvents()


def feedback(w):
    rx = w.rx_thread
    now = time.perf_counter()
    rx.feedback.status(now, w.status_info)
    rx._dispatch(
        generated_upper_protocol.PACKET_TYPE_SERVO_ANGLE,
        struct.pack(">30i", *w.last_servo_abs_all),
        now,
        700,
    )
    rx._dispatch(
        generated_upper_protocol.PACKET_TYPE_ENCODER_RAW,
        struct.pack(">21H", *([1000] * 21)),
        now,
        701,
    )
    rx._dispatch(
        generated_upper_protocol.PACKET_TYPE_SERVO_RAW, struct.pack(">30h", *range(30)), now, 702
    )
    rx._dispatch(
        generated_upper_protocol.PACKET_TYPE_SERVO_TELEM,
        struct.pack(">hhhBB", -6, 7, 90, 120, 42) * 30,
        now,
        703,
    )


def start(w, mode):
    w._cl_mode = mode
    feedback(w)
    w._tension_last = None if mode == "position" else (time.perf_counter(), (3.0, 1.0, 1.0))
    assert w._start_cl_gate_reason() is None
    w._start_closed_loop()
    assert w._experiment is not None, w.ctrl_log.toPlainText()
    return w._experiment


def tick(w, *, overload=False):
    feedback(w)
    if w._cl_mode != "position":
        w._tension_feed((-5400 if overload else -300, -110, -120, 4, 5, 6, 7, 8))
    with ThreadPoolExecutor(max_workers=1) as worker:
        worker.submit(w._cl_tick).result()
    w.rx_thread._drain_tx()
    w._drain_ui_queue()


def rows(run, stream):
    with (run.path / f"{stream}.csv").open(encoding="utf-8-sig", newline="") as fh:
        return list(csv.DictReader(fh))


def finish(run):
    run.thread.join(3)
    assert not run.thread.is_alive()
    events = [
        json.loads(line) for line in (run.path / "events.log").read_text("utf-8").splitlines()
    ]
    assert events[0]["event"] == "CL_START" and events[-1]["event"] == "CL_STOP"
    return events


@pytest.mark.parametrize("mode", exp.MODES)
def test_all_modes_each_tick_and_raw_frames(window, mode):
    w = window
    run = start(w, mode)
    tick(w)
    w.cl_edits["roll_tgt"].setText("1.25")
    w._refresh_cl_param_cache()
    tick(w)
    assert w.cl_enabled, w.ctrl_log.toPlainText()
    w._stop_closed_loop("手动停止")
    assert w.rx_thread.experiment is None
    feedback(w)  # 停环后反馈不能继续写入
    events = finish(run)
    params = json.loads((run.path / "parameters.json").read_text("utf-8"))
    assert params["mode"] == mode and params["settings"]["k_roll"] == "3"
    assert any(e["event"] == "PARAM_CHANGE" and e["data"]["roll_tgt"] == "1.25" for e in events)
    assert events[-1]["data"]["reason"] == "手动停止"
    assert events[-1]["data"]["dropped"] == {}
    data = rows(run, "control")
    assert [r["tick"] for r in data] == ["1", "2"]
    assert all(r["valid_step"] == "1" for r in data)
    servo = rows(run, "servo")
    assert [r["kind"] for r in servo] == ["abs", "raw", "telem"] * 2
    assert servo[0]["M27_abs"] == "1020" and not servo[0]["M27_raw"]
    assert servo[0]["abs_rx_seq"] == data[0]["abs_rx_seq"] == "2"
    assert servo[1]["M29_raw"] == "29" and servo[2]["M27_volt"] == "12.0"
    encoder = rows(run, "encoder")
    assert encoder[0]["enc_rx_seq"] == data[0]["enc_rx_seq"] == "2"
    assert len(encoder) == 2 and encoder[0]["J16"] == encoder[0]["J17"] == "1000"
    assert set(encoder[0]) == {"t_s", "p4_ms", "enc_rx_seq", "J16", "J17"}
    assert params["schema_version"] == 2
    assert encoder[0]["p4_ms"] == "701" and float(encoder[0]["t_s"]) >= 0
    if mode == "position":
        assert not rows(run, "tension") and len(w._pos_diag_rows) == 1
        assert params["start_tension_error"]
    else:
        tension = rows(run, "tension")
        assert len(tension) == 2 and tension[0]["ch1_raw"] == "-300"
        assert float(data[0]["tension_rx_s"]) == pytest.approx(float(tension[0]["t_s"]), abs=1e-8)
    if mode in ("impedance", "force"):
        assert float(data[0]["m27_abs_rx_s"]) == pytest.approx(float(servo[0]["t_s"]), abs=1e-8)
        assert data[0]["tx_state"] == "2"
        assert float(data[0]["written_s"]) >= float(data[0]["queued_s"]) >= float(data[0]["t_s"])
        assert float(data[0]["f1_target_N"]) > 0
    if mode in ("tension", "tight"):
        assert float(data[0]["f1_target_N"]) > 0 and not w._diag_rows


def test_overload_logged_at_sample_time_and_restart_locked(window):
    w = window
    first = start(w, "impedance")
    tick(w)
    w._tension_feed((-5400, -110, -120, 4, 5, 6, 7, 8))
    assert not w.cl_enabled and w.estop_latched and w._lease_blocked
    w.rx_thread._drain_tx()
    assert w.rx_thread.serial.getvalue().endswith(protocol.build_stop_cmd())
    assert w._start_cl_gate_reason() is not None
    events = finish(first)
    assert "过载" in events[-1]["data"]["reason"]
    req = next(e for e in events if e["event"] == "STOP_REQUEST")
    assert not req["data"]["hold"] and req["data"]["queued"]
    assert float(rows(first, "tension")[-1]["f1_N"]) > 50
    # 收帧时已急停，无需再等下一个控制拍。
    assert len(rows(first, "control")) == 1


def test_queue_overflow_cannot_block_stop(tmp_path, monkeypatch):
    monkeypatch.setattr(exp, "ROOT", tmp_path)
    entered, resume = threading.Event(), threading.Event()
    notices = []

    def notify(message):
        notices.append(message)
        if len(notices) == 1:
            entered.set()
            resume.wait(2)

    run = exp.Experiment("force", {}, notify, capacity=2)
    assert entered.wait(2)
    for i in range(15):
        run.event("TEST", {"i": i})
    run.stop("保护停环")
    assert run.thread.is_alive()
    resume.set()
    events = finish(run)
    assert events[-1]["data"]["dropped"] == {"event": 13}
    assert events[-1]["data"]["reason"] == "保护停环"
    assert any(e["event"] == "QUEUE_FULL" for e in events)


def test_io_failure_does_not_interrupt_controller(window, tmp_path, monkeypatch):
    not_dir = tmp_path / "file"
    not_dir.write_text("keep")
    monkeypatch.setattr(exp, "ROOT", not_dir)
    run = start(window, "impedance")
    run.thread.join(2)
    tick(window)
    assert window.cl_enabled and "自动记录失败" in window.ctrl_log.toPlainText()
    window._stop_closed_loop("手动停止")
    assert not_dir.read_text() == "keep"


@pytest.mark.parametrize("action", ["close", "disconnect"])
def test_shutdown_flushes_before_exit(window, action):
    run = start(window, "impedance")
    tick(window)
    if action == "close":
        window.close()
        assert not run.thread.is_alive()
    else:
        window._disconnect()
    events = finish(run)
    assert events[-1]["data"]["rows"] == dict(servo=3, control=1, encoder=1, tension=1)
    if action == "close":
        assert any(e["event"] == "APP_CLOSE" for e in events)
    else:
        assert events[-1]["data"]["reason"] == "断开连接"


def test_gate_rejection_no_directory(window, monkeypatch):
    monkeypatch.setattr(window, "_reject", lambda *args, **kwargs: None)
    window._cl_mode = "tension"
    window.cl_auto_tune_check.setChecked(True)
    window._tension_last = None
    window._start_closed_loop()
    assert not window.cl_enabled and window._experiment is None and not exp.ROOT.exists()
    assert not (paths.ROOT / "run_data" / "sine").exists()


def test_enable_alone_and_stop_while_armed_do_not_log(window, monkeypatch):
    w = window
    monkeypatch.setattr(settings, "DIRECT_LOG_ON", True)
    w.armed = False
    w.status_info["state"] = protocol.SYSTEM_STATE_RUN_DIRECT
    w._on_admit_poll()
    assert w.armed and not w.cl_enabled and not w._direct_log_timer.isActive()
    feedback(w)
    w._tension_feed((-300, -110, -120, 4, 5, 6, 7, 8))
    assert not exp.ROOT.exists() and not (paths.ROOT / "run_data" / "direct").exists()
    run = start(w, "impedance")
    assert w._direct_log_timer.isActive()
    tick(w)
    w._toggle_closed_loop()
    assert w.armed and not w._direct_log_timer.isActive()
    assert w._direct_log_fp is None and w._experiment is None
    w._record_direct_row()
    feedback(w)
    assert finish(run)[-1]["data"]["rows"]["encoder"] == 1
    assert len(list((paths.ROOT / "run_data" / "direct").glob("*.csv"))) == 1


@pytest.mark.parametrize(
    "mode,option",
    [
        ("tension", "cl_tension_sine_check"),
        ("tension", "cl_auto_tune_check"),
        ("c1_position", "cl_c1_sine_check"),
        ("c1_position", "cl_c1_auto_check"),
    ],
)
def test_preselected_tests_open_only_for_matching_running_loop(window, mode, option):
    w = window
    w._cl_mode = mode
    getattr(w, option).setChecked(True)
    folder = paths.ROOT / "run_data" / "sine"
    assert not folder.exists() and not exp.ROOT.exists()
    unrelated = start(w, "impedance")
    assert not folder.exists()
    w._stop_closed_loop("手动停止")
    finish(unrelated)
    for i in (1, 2):
        run = start(w, mode)
        tick(w)
        assert w.cl_enabled, w.ctrl_log.toPlainText()
        assert w._sine_log_fp is not None and w._sine_log_n == 1
        w._stop_closed_loop("手动停止")
        assert finish(run)[-1]["data"]["rows"]["control"] == 1
        assert len(list(folder.glob("*.csv"))) == i
        assert w._sine_log_fp is None


def test_closed_loop_continues_across_plot_pause_and_clear(window):
    w = window
    run = start(w, "impedance")
    tick(w)
    w.pause_btn.click()
    assert w.plot_frozen
    tick(w)
    w._clear_buffers()
    tick(w)
    w.pause_btn.click()
    tick(w)
    w._toggle_closed_loop()
    events = finish(run)
    assert events[-1]["data"]["rows"] == dict(control=4, encoder=4, servo=12, tension=4)
    assert [int(r["tick"]) for r in rows(run, "control")] == [1, 2, 3, 4]
    assert not (paths.ROOT / "run_data" / "direct").exists()
    assert {p.name for p in run.path.iterdir()} == {
        "control.csv",
        "encoder.csv",
        "servo.csv",
        "tension.csv",
        "parameters.json",
        "events.log",
    }


def test_batched_frames_are_not_collapsed_by_timestamp(window):
    run = start(window, "position")
    rx = window.rx_thread
    stamp = time.perf_counter()
    for value in range(1, 101):
        rx._dispatch(
            generated_upper_protocol.PACKET_TYPE_ENCODER_RAW,
            struct.pack(">21H", *([value] * 21)),
            stamp,
            value,
        )
    window._stop_closed_loop("手动停止")
    assert finish(run)[-1]["data"]["rows"]["encoder"] == 100
    frames = rows(run, "encoder")
    assert len({r["t_s"] for r in frames}) == 1
    assert [int(r["enc_rx_seq"]) for r in frames] == list(range(2, 102))
    assert [int(r["J16"]) for r in frames] == list(range(1, 101))

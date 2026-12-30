"""离屏运行，只允许模拟串口，所有数据写入 pytest 临时目录。"""

import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["MMHAND_SAFETY_LOG"] = "0"
os.environ["MMHAND_DIRECT_LOG"] = "0"
os.environ["MMHAND_EXPERIMENT_LOG"] = "0"
os.environ.pop("MMHAND_TELEMETRY", None)


@pytest.fixture(scope="session", autouse=True)
def isolate_hardware(tmp_path_factory):
    import serial
    from serial.tools import list_ports

    from wrist import paths
    from wrist.recording import experiment, export, session_log

    root = tmp_path_factory.mktemp("wrist")

    def block_serial(*args, **kwargs):
        raise AssertionError("离线测试禁止打开真实串口")

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(serial, "Serial", block_serial)
        patch.setattr(list_ports, "comports", lambda: [])
        patch.setattr(paths, "ROOT", root)
        patch.setattr(export, "EXPORT_DIR", root / "scope_exports")
        patch.setattr(experiment, "ROOT", root / "experiments")
        patch.setattr(session_log, "SESSION_LOG_DIR", str(root / "log"))
        yield


def fresh_wrist_feedback(w):
    """Populate an actual timestamped feedback set, including the P4 lease domain."""
    import time

    w.t0 = w._status_rx_at = time.perf_counter()
    w.status_info.update(
        active_motor_mask=0x38000000,
        servo_online=0x38000000,
        encoder_online=0x30000,
        control_mode=1,
        direct_reject=0,
    )
    w.last_servo_abs_all = [0] * 30
    for j in (16, 17):
        w.channels[f"enc_raw_{j}"].buf.append(0, w._enc_filt_raw[j])
    for m, v in w._motor_origin.items():
        w.channels[f"m{m}_abs"].buf.append(0, v or 0)
        w.last_servo_abs_all[m] = v or 0
    w._cl_stop_request = None

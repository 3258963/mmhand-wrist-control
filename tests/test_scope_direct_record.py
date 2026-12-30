"""直控录制与按时间戳并表导出（2026-12-11）。

守两件事，都是现场真出过的问题：

1. **直控的目标值要落盘**。点动/Go/斜坡不走闭环律，`m*_tgt` 通道原先只在
   `_apply_force_step`/`_cl_tick` 里被写 → 直控导出里没有目标列，
   "指令 vs 实测"无法计算。
2. **导出必须按各自时间戳并表**。ABS/遥测/磁编是三条独立上行流，
   旧实现按列尾对齐直接并排 → 同一行混进不同时刻的量（实测 12002 行里
   只有 1745 个不同时间戳）。
"""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import csv
import math

import pytest
from PySide6.QtWidgets import QApplication

import wrist.hardware.p4.transport as transport
import wrist.paths as paths
import wrist.recording.export as export
import wrist.recording.export as exports
import wrist.recording.safety as safety
import wrist.settings as settings
import wrist.ui.window as scope
from wrist.recording import session_log


@pytest.fixture
def win(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {})
    monkeypatch.setattr(safety, "safety_log", lambda *a, **kw: None)
    monkeypatch.setattr(session_log, "close_session_log", lambda: None)
    w = scope.ScopeWindow(default_port="COM_TEST")
    w.connected = w.armed = True
    w.rx_thread = transport.SerialRxThread("COM_TEST", w.rx_queue)
    w.last_servo_abs_all = [0] * 30
    w.targets = {27: 100, 28: 200, 29: 300}
    w._latest_t = 1.0
    for m, pos in w.targets.items():
        w.channels[f"m{m}_abs"].buf.append(1.0, pos)
        w.channels[f"m{m}_speed"].buf.append(1.0, 13.0)
    yield w
    w.rx_thread = None
    w._direct_log_close()
    w.close()
    app.processEvents()


def test_direct_send_records_target_on_channel(win):
    """直控下发后，m*_tgt 通道必须有值（闭环那条路径不参与直控）。"""
    assert math.isnan(win.channels["m27_tgt"].buf.last())
    win._send_direct_targets({27: 1234}, "DIRECT")
    assert win.channels["m27_tgt"].buf.last() == 1234.0
    assert win.channels["m27_tgt"].buf.last_sample()[0] == pytest.approx(1.0)


def test_direct_row_writes_pos_speed_target_and_time(win, monkeypatch, tmp_path):
    monkeypatch.setattr(settings, "DIRECT_LOG_ON", True)
    monkeypatch.setattr(paths, "ROOT", tmp_path)
    win._send_direct_targets({27: 1234}, "DIRECT")
    # 即使显式启用了兼容表，单独使能和点动也不启动 CSV。
    win._direct_log_open()
    win._record_direct_row()
    assert not (tmp_path / "run_data").exists()
    win.cl_enabled = True
    win._direct_log_open()
    for _ in range(2):
        win._record_direct_row()
    win._direct_log_close()
    win.cl_enabled = False
    win._record_direct_row()  # 停环后迟到的定时器事件不能再次开文件

    files = list((tmp_path / "run_data" / "direct").glob("direct_*.csv"))
    assert len(files) == 1
    with files[0].open(encoding="utf-8") as fh:
        lines = [ln for ln in fh.read().splitlines() if not ln.startswith("#")]
    header = lines[0].split(",")
    row = dict(zip(header, lines[1].split(",")))
    assert header[:2] == ["t_s", "M27_abs"]
    assert "M27_speed" in header and "M27_tgt" in header
    assert float(row["t_s"]) >= 0.0
    assert row["M27_abs"] == "100" and row["M27_speed"] == "13"
    assert row["M27_tgt"] == "1234"


def test_merged_export_aligns_by_timestamp_not_by_tail(monkeypatch, tmp_path):
    """两列各自采样：并表后同一行的值必须属于**同一时刻**。"""
    monkeypatch.setattr(export, "EXPORT_DIR", tmp_path)
    # abs 每秒 1 点，speed 每秒 2 点，起点不同 → 按列尾对齐一定错位
    t_abs, v_abs = [0.0, 1.0, 2.0], [10.0, 20.0, 30.0]
    t_spd, v_spd = [0.5, 1.0, 1.5, 2.0], [100.0, 200.0, 300.0, 400.0]
    path = export.dump_csv_merged(
        "merged.csv", ["abs", "speed"], [("abs", t_abs, v_abs), ("speed", t_spd, v_spd)]
    )
    assert path is not None

    with path.open(encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    assert [float(r["t_s"]) for r in rows] == [0.0, 0.5, 1.0, 1.5, 2.0]
    # 每个时间戳只填自己那一列，另一列留空 —— 绝不把别的时刻的值并进来
    assert [(r["abs"], r["speed"]) for r in rows] == [
        ("10.00", ""),
        ("", "100.00"),
        ("20.00", "200.00"),
        ("", "300.00"),
        ("30.00", "400.00"),
    ]


def test_merged_export_keeps_missing_values_blank(monkeypatch, tmp_path):
    monkeypatch.setattr(export, "EXPORT_DIR", tmp_path)
    nan = math.nan
    path = export.dump_csv_merged("nan.csv", ["a"], [("a", [0.0, 1.0], [5.0, nan])])
    with path.open(encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    assert rows[0]["a"] == "5.00" and rows[1]["a"] == ""

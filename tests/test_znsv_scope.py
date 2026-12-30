"""离屏测试张力选项、分页面刷新和主图缓存，不打开串口或保存现场布局。"""

import math
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

import wrist.geometry.model as geometry
import wrist.hardware.znsv.transmitter as transmitter
import wrist.recording.export as exports
import wrist.ui.window as scope


@pytest.fixture
def window(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {"tension_link": {"hz": "250.0"}})
    monkeypatch.setattr(exports, "save_layout_json", lambda *_: None)
    monkeypatch.setattr(scope.ScopeWindow, "_list_ports", staticmethod(lambda: ["COM23"]))
    w = scope.ScopeWindow(default_port="MEM")
    w._toggle_rt_window()
    w.rt_window._timer.stop()
    try:
        yield w
    finally:
        w.close()
        app.processEvents()


@pytest.mark.parametrize(
    ("saved", "expected"),
    [("", ""), ("COM9", ""), ("COM23", "COM23"), ("SIM-A", "SIM-A")],
)
def test_port_requires_selection_unless_saved_device_is_present(monkeypatch, saved, expected):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {"tension_link": {"port": saved}})
    monkeypatch.setattr(exports, "save_layout_json", lambda *_: None)
    monkeypatch.setattr(scope.ScopeWindow, "_list_ports", staticmethod(lambda: ["SIM-A", "COM23"]))
    w = scope.ScopeWindow()
    try:
        w._toggle_rt_window()
        assert w.tension_port_combo.currentText() == expected
        assert w._tension_sensor is None and not w.connected and not w.armed
        if not expected:
            assert w.tension_port_combo.currentIndex() == -1
            w._toggle_tension_port()
            assert "请先选择串口" in w.tension_status.text()
            assert w._tension_sensor is None
        w.tension_port_combo.setCurrentText("COM23")
        assert w._tension_link_saved["port"] == "COM23"
    finally:
        w.close()
        app.processEvents()


def test_legacy_250_migrates_once_and_explicit_choice_survives(window, monkeypatch):
    w = window
    assert w.tension_hz_combo.currentText() == "200"
    assert w.tension_hz_combo.findText("250") >= 0
    w.tension_hz_combo.setCurrentText("250")
    assert w._tension_poll_hz_from_ui() == 250
    saved = dict(tension_link=dict(w._tension_link_saved), tension_link_version=2)
    monkeypatch.setattr(exports, "load_layout_json", lambda: saved)
    w._load_layout()
    assert w._tension_link_saved["hz"] == "250"
    monkeypatch.setattr(exports, "load_layout_json", lambda: {"tension_link": {"hz": "125"}})
    w._load_layout()
    assert w._tension_link_saved["hz"] == "125"


def test_status_distinguishes_verified_and_fallback(window):
    w = window
    s = transmitter.ZnsvTransmitter(hz=200)
    w._tension_sensor = s
    w._tension_port_name = "COM23@600000"

    class Port:
        latency_ms = 1
        fallback_reason = ""

    s._port = Port()
    try:
        s._responses.append((time.perf_counter(), 3.1))
        w._tension_status_refresh()
        assert "FTDI 1 ms" in w.tension_status.text()
        assert "设定200Hz 实收1Hz" in w.tension_status.text()
        assert "3.1 ms" in w.tension_status.toolTip()
        s._port.latency_ms = None
        s._port.fallback_reason = "端口不符"
        s.period = 0.004
        w._tension_status_refresh()
        assert "VCP" in w.tension_status.text() and "建议200Hz" in w.tension_status.text()
        assert "端口不符" in w.tension_status.toolTip()
    finally:
        w._tension_sensor = None


def test_page_switch_and_hide_keep_recording_but_skip_paint(window, monkeypatch):
    w, rt = window, window.rt_window
    pose = (0.0, 0.0, geometry.wrist_eval(0.0, 0.0), 0.0, 0.0)
    monkeypatch.setattr(w, "_r_at_current", lambda: pose)
    calls = []
    for widget, method, label in (
        (rt._t_curve, "setData", "graph"),
        (rt.estimate_panel, "refresh", "estimate"),
        (rt, "_refresh_channels", "channels"),
        (rt, "_refresh_lengths", "lengths"),
    ):
        monkeypatch.setattr(widget, method, lambda *a, label=label, **k: calls.append(label))
    w._tension_len_folded = True
    w._tension_last = (time.perf_counter(), (3.0, 1.0, 1.0))
    before = len(rt._force_rows)
    rt._refresh()
    assert calls == ["graph"] and math.isfinite(rt._force_rows[-1][-1])
    rt.tabs.setCurrentIndex(1)
    rt._refresh()
    rt.tabs.setCurrentIndex(2)
    rt._refresh()
    rt.tabs.setCurrentIndex(0)
    rt.force_plot_show.setChecked(False)
    rt._refresh()
    rt.force_plot_show.setChecked(True)
    rt.hide()
    rt._refresh()
    assert calls == ["graph", "channels", "estimate"]
    assert len(rt._force_rows) == before + 5
    w._tension_last = None
    rt._refresh()
    assert math.isnan(rt._force_rows[-1][-1])


def test_force_history_excludes_old_peak_and_keeps_gaps(window):
    rt = window.rt_window
    rt._record_force(0.0, 1000.0, 900.0, 1000.0)
    rt._record_force(20.0, 2.0, 3.0, 1.0)
    rt._record_force(21.0, None, None, None)
    rt._record_force(31.0, 2.0, 3.0, 2.0)
    rt._update_force_plots(31.0)
    x, y = rt._t_curve.getData()
    assert x.tolist() == [20.0, 21.0, 31.0] and math.isnan(y[1])
    assert rt._t_plot.getViewBox().viewRange()[1][1] < 3.0
    assert rt._force_rows[0][-1] == 1000.0


def test_tension_only_plot_refreshes_then_freezes_and_resumes(window, monkeypatch):
    w = window
    ch = w.channels["tension_f1"]
    ch.tree_item.setCheckState(0, Qt.Checked)
    monkeypatch.setattr(w, "_target_points", lambda: 1000)
    w._plot_tick()
    assert not w.connected
    w._tension_feed((-100,) * 8)
    w._plot_tick()
    assert w._hover_series[ch.name][2].tolist() == pytest.approx([0.980665])
    original = w._hover_series[ch.name]
    calls = []
    set_data = ch.curve.setData

    def track(*a, **kw):
        calls.append(True)
        set_data(*a, **kw)

    monkeypatch.setattr(ch.curve, "setData", track)
    w._plot_dirty = True
    w._plot_tick()
    assert not calls and w._hover_series[ch.name] is original
    w._toggle_pause()
    w._tension_feed((-300,) * 8)
    w._plot_tick()
    assert w._hover_series[ch.name][0].tolist() == original[0].tolist()
    assert ch.buf.count == 2
    w._toggle_pause()
    assert w._hover_series[ch.name][2].tolist() == pytest.approx([0.980665, 2.941995])
    ch.buf.clear()
    w._update_plot()
    assert not w._hover_series[ch.name][0].size


def test_trend_reuses_image_until_data_size_or_color_changes(window):
    spark = window.rt_window.cards[0].spark
    values = [(-1.0) ** i for i in range(240)]
    spark.set_data(values)
    spark.grab()
    image = spark._image
    assert image is not None and not image.isNull()
    spark.set_data([9.0] + values)
    spark.grab()
    assert spark._image is image
    spark.set_data([1.0] * 240)
    spark.grab()
    assert spark._image is not image
    image = spark._image
    spark._color = "#aacc11"
    spark.grab()
    assert spark._image is not image
    image = spark._image
    spark.resize(spark.width() + 3, spark.height())
    spark.grab()
    assert spark._image is not image
    spark.set_data([])
    spark.grab()
    assert spark._data == []


def test_length_table_compares_v4_total_with_model_zero(window):
    rt = window.rt_window
    zero = geometry.wrist_eval(0.0, 0.0)
    out = geometry.wrist_eval(0.12, -0.15)
    rt._refresh_lengths((0, 0, out, None, None), zero)
    for i, cells in enumerate(rt.len_cells):
        before = 1000 * zero.s_m[geometry.ROLL][i]
        after = 1000 * out.s_m[geometry.ROLL][i]
        assert [c.text() for c in cells] == [
            f"{before:.2f}",
            f"{after:.2f}",
            f"{after - before:+.2f}",
        ]
    rt._refresh_lengths(None, zero)
    for zero_cell, value, diff in rt.len_cells:
        assert zero_cell.text() != "--"
        assert value.text() == diff.text() == "--"

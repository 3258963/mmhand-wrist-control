"""图区交互：悬停读数（最近采样点）+ 双击加/删水平标记线。

2026-11-24 新增功能，覆盖：
- 悬停浮层出现、列出该 x 上每条可见曲线的采样值、并高亮这些采样点；
- 双击图区加一条标记线，双击该线（±6px）删除它；
- 多条标记线时只删命中的那一条；
- 鼠标离开图区后浮层收起。
"""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import math
import time

import numpy as np
import pytest
from PySide6.QtCore import QEvent, QPointF, Qt
from PySide6.QtGui import QMouseEvent
from PySide6.QtWidgets import QApplication

import wrist.recording.export as exports
import wrist.ui.plot as plot
import wrist.ui.window as scope

# 其它测试模块可能把 ScopeWindow._save_layout 换成 no-op（类属性、全局生效）。
# 这里记下导入时的真身，存档用例里显式还原，保证与运行顺序无关。
_REAL_SAVE_LAYOUT = scope.ScopeWindow._save_layout


@pytest.fixture(scope="module")
def win():
    real_load = exports.load_layout_json
    exports.load_layout_json = lambda: {}
    app = QApplication.instance() or QApplication([])
    w = scope.ScopeWindow(default_port="COM_TEST")
    w.show()
    # 灌 30s 数据（两条曲线）
    t = 0.0
    for _ in range(3000):
        t += 0.01
        w.channels["enc_raw_16"].buf.append(t, 8200 + 600 * math.sin(t))
        w.channels["m27_abs"].buf.append(t, 5000 + 900 * math.sin(0.5 * t))
    w._latest_t = t
    for key in ("enc_raw_16", "m27_abs"):
        w.channels[key].tree_item.setCheckState(0, Qt.Checked)
    w._plot_dirty = True
    w._update_plot()
    app.processEvents()
    yield w
    w._admit_timer.stop()
    w._zero_timer.stop()
    w._ramp_timer.stop()
    w._cl_timer.stop()
    w.close()
    exports.load_layout_json = real_load
    app.processEvents()


def _dbl(win, view_x: float, view_y: float) -> None:
    vb = win.plot.getPlotItem().vb
    wp = win.plot.mapFromScene(vb.mapViewToScene(QPointF(view_x, view_y)))
    ev = QMouseEvent(
        QEvent.MouseButtonDblClick,
        QPointF(wp),
        QPointF(wp),
        Qt.LeftButton,
        Qt.LeftButton,
        Qt.NoModifier,
    )
    win.plot.mouseDoubleClickEvent(ev)


def test_hover_shows_nearest_sample(win):
    vb = win.plot.getPlotItem().vb
    win._on_plot_mouse_moved(vb.mapViewToScene(QPointF(15.0, 8600.0)))
    tip = win._hover_tip
    assert tip.isVisible()
    text = tip.text()
    assert "J16 raw" in text and "M27 ABS" in text
    # 每条可见曲线一个高亮点
    assert len(win._hover_dots.data) == 2
    # 读数应该取自 15s 附近的采样（t 步长 0.01，容差一拍）
    assert "14.9" in text or "15.0" in text


def test_hover_hides_on_leave(win):
    vb = win.plot.getPlotItem().vb
    win._on_plot_mouse_moved(vb.mapViewToScene(QPointF(15.0, 8000.0)))
    assert win._hover_tip.isVisible()
    win._hide_hover()
    assert not win._hover_tip.isVisible()
    assert len(win._hover_dots.data) == 0


def test_double_click_adds_and_removes_marker(win):
    win._h_markers.clear()
    _dbl(win, 12.0, 8600.0)
    assert len(win._h_markers) == 1
    y = win._h_markers[0].value()
    assert 8400 < y < 8800
    # 同一位置再双击 → 删除
    _dbl(win, 12.0, 8600.0)
    assert len(win._h_markers) == 0


def test_markers_delete_individually(win):
    win._h_markers.clear()
    for yy in (4300.0, 5200.0, 6100.0):
        _dbl(win, 10.0, yy)
    assert len(win._h_markers) == 3
    _dbl(win, 10.0, 5200.0)  # 只删中间那条
    ys = sorted(round(m.value()) for m in win._h_markers)
    assert len(ys) == 2
    assert all(abs(v - 5200) > 100 for v in ys)
    for m in list(win._h_markers):
        win._remove_h_marker(m)
    assert len(win._h_markers) == 0


def test_double_click_outside_viewbox_ignored(win):
    win._h_markers.clear()
    # 图区外的点（左下角外边距）不应加标记线
    ev = QMouseEvent(
        QEvent.MouseButtonDblClick,
        QPointF(2, 2),
        QPointF(2, 2),
        Qt.LeftButton,
        Qt.LeftButton,
        Qt.NoModifier,
    )
    win.plot.mouseDoubleClickEvent(ev)
    assert len(win._h_markers) == 0


def test_clear_button_removes_markers(win):
    """「清空」按钮 = 清曲线数据 + 清标记线（用户 2026-11-24 定案）。"""
    win._clear_h_markers()
    _dbl(win, 10.0, 5000.0)
    _dbl(win, 10.0, 6000.0)
    assert len(win._h_markers) == 2
    win._clear_buffers()
    assert len(win._h_markers) == 0


def test_markers_persist_across_restart(win, monkeypatch):
    """标记线写进布局存档，重启后按原 y 恢复。"""
    captured = {}
    monkeypatch.setattr(exports, "save_layout_json", lambda d: captured.update(d))
    monkeypatch.setattr(scope.ScopeWindow, "_save_layout", _REAL_SAVE_LAYOUT)
    # _save_layout 在离屏测试里会主动跳过写盘，这里临时把平台串换掉
    monkeypatch.setenv("QT_QPA_PLATFORM", "minimal")
    win._clear_h_markers()
    _dbl(win, 10.0, 5000.0)
    _dbl(win, 10.0, 6000.0)
    win._save_layout()
    assert len(captured.get("h_markers", [])) == 2

    saved = dict(captured)
    monkeypatch.setattr(exports, "load_layout_json", lambda: saved)
    w2 = scope.ScopeWindow(default_port="COM_TEST")
    try:
        ys = sorted(round(m.value(), 1) for m in w2._h_markers)
        assert len(ys) == 2
        assert abs(ys[0] - 5000) < 80 and abs(ys[1] - 6000) < 80
    finally:
        w2._admit_timer.stop()
        w2._zero_timer.stop()
        w2._ramp_timer.stop()
        w2._cl_timer.stop()
        w2.close()


@pytest.fixture
def pause_scope(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(exports, "load_layout_json", lambda: {})
    monkeypatch.setattr(exports, "save_layout_json", lambda _: True)
    w = scope.ScopeWindow(default_port="COM_TEST")
    w.show()
    w.preset_combo.setCurrentText("全清")
    for key in ("enc_raw_16", "m27_abs"):
        w.channels[key].tree_item.setCheckState(0, Qt.Checked)
    w.yauto_check.setChecked(False)
    w.plot.getViewBox().setYRange(0, 110, padding=0)
    monkeypatch.setattr(w, "_target_points", lambda: 200)
    w._session_wall_t0 = 1700000000.123
    for i in range(3000):
        w.channels["enc_raw_16"].buf.append(i / 100, 100.0 if i == 1503 else 5.0)
        w.channels["m27_abs"].buf.append(i / 100 + 0.004, 50.0)
    w._latest_t = 29.994
    w._update_plot()
    app.processEvents()
    yield w
    w.close()
    app.processEvents()


def _hover_at(w, stamp, height):
    vb = w.plot.getViewBox()
    w._on_plot_mouse_moved(vb.mapViewToScene(QPointF(stamp, height)))
    if not w.plot_frozen:
        return w._hover_tip.text()
    table = w._pause_readout
    assert table.isVisible() and not w._hover_tip.isVisible()
    return "\n".join(
        "   ".join(table.item(row, col).text() for col in range(3))
        for row in range(table.rowCount())
    )


def test_paused_hover_stays_outside_plot_and_value_precedes_timestamp(pause_scope):
    w = pause_scope
    w.resize(1366, 768)
    QApplication.processEvents()
    original = w.plot.size()
    w.pause_btn.click()
    QApplication.processEvents()
    table = w._pause_readout
    assert [table.horizontalHeaderItem(i).text() for i in range(3)] == ["通道", "原值", "采样时间"]
    assert w.plot.size() == original and not w.legend.isVisible()
    for stamp in (0.001, 15.03, 29.99):
        for height in (1.0, 55.0, 109.0):
            _hover_at(w, stamp, height)
            assert w.plot.size() == original
            assert not w._hover_tip.isVisible()
            for widget in (table, w.paused_text):
                assert (
                    widget.mapTo(w, widget.rect().topRight()).x()
                    < w.plot.mapTo(w, w.plot.rect().topLeft()).x()
                )
    lines = _hover_at(w, 15.03, 100.0).splitlines()
    assert lines[0].split() == ["J16", "raw", "100.00", "15.030", "s"]
    assert lines[1].split() == ["M27", "ABS", "50.00", "15.034", "s"]
    assert all(dot["brush"].style() == Qt.NoBrush for dot in w._hover_dots.data)
    w.plot.getViewBox().setXRange(15.0, 16.0, padding=0.0)
    assert table.item(0, 1).text() == "—" and not w.vLine.isVisible()
    w.pause_btn.click()
    QApplication.processEvents()
    assert not table.isVisible() and w.legend.isVisible()
    text = _hover_at(w, 15.03, 100.0)
    assert w._hover_tip.isVisible() and "原值 · 采样时间" in text
    assert text.index("100.00") < text.index("15.030 s", text.index("J16 raw"))


def test_pause_table_tracks_channels_clear_and_missing_values(pause_scope):
    w = pause_scope
    w.pause_btn.click()
    # 选择十二条没有数据的腕部通道，保留滚动和空值检查。
    for motor in (27, 28, 29):
        for key in ("speed", "load", "current", "temp"):
            w.channels[f"m{motor}_{key}"].tree_item.setCheckState(0, Qt.Checked)
    w._plot_tick()
    QApplication.processEvents()
    lines = _hover_at(w, 15.03, 100.0).splitlines()
    assert len(lines) == 14
    assert sum(line.endswith("—   —") for line in lines) == 12
    row = next(i for i, line in enumerate(lines) if "J16 raw" in line)
    assert "100.00" in lines[row] and any("15.034 s" in line for line in lines)
    assert w._pause_readout.verticalScrollBar().maximum() > 0
    w._on_plot_mouse_moved(QPointF(-1.0, -1.0))
    assert "上次游标" in w.paused_text.text() and not w.vLine.isVisible()
    assert w._pause_readout.item(row, 1).text() == "100.00"
    w.plot.getViewBox().setXRange(15.0, 16.0, padding=0.0)
    assert w._pause_readout.item(row, 1).text() == "—"
    _hover_at(w, 15.03, 100.0)
    w._clear_buffers()
    assert w._pause_readout.item(row, 2).text() == "—"
    assert not w._hover_tip.isVisible()


def test_pause_restores_original_peak_and_individual_sample_times(pause_scope):
    w = pause_scope
    ch = w.channels["enc_raw_16"]
    t, v = w._visible_series[ch.name]
    assert len(t) < 3000 and t[v.argmax()] == 15.03
    # 暂停前已入缓冲但尚未显示的帧不能推走画面。
    ch.buf.append(30.5, 900.0)
    w._latest_t = 30.5
    w.pause_btn.click()
    t, v = w._visible_series[ch.name]
    assert len(t) == 3000 and t[v.argmax()] == 15.03 and max(v) == 100.0
    lines = _hover_at(w, 15.030, 95.0).splitlines()
    assert any("J16 raw" in x and "15.030 s" in x and "100.00" in x for x in lines)
    assert any("M27 ABS" in x and "15.034 s" in x and "50.00" in x for x in lines)
    w.abstime_check.setChecked(True)
    text = _hover_at(w, 15.030, 95.0)
    prefix = time.strftime("%H:%M:%S", time.localtime(1700000015))
    assert prefix + ".153" in text and prefix + ".157" in text
    assert w.time_axis.tickStrings([15.03], 1, 0.01) == [prefix + ".153"]


def test_pause_survives_overwrite_style_change_and_zoom(pause_scope):
    w = pause_scope
    ch = w.channels["enc_raw_16"]
    w.pause_btn.click()
    vb = w.plot.getViewBox()
    vb.setXRange(15.0, 15.1, padding=0)
    for i in range(ch.buf.capacity + 5):
        ch.buf.append(100.0 + i / 100, 999.0)
    w._latest_t = ch.buf.last_sample()[0]
    w._plot_dirty = True
    w._plot_tick()
    w._set_plot_aa(w.aa_check.isChecked())
    w.norm_check.setChecked(True)
    w._plot_tick()
    assert vb.viewRange()[0] == pytest.approx([15.0, 15.1])
    assert "100.00" in _hover_at(w, 15.03, 1.0)
    t, v = w._visible_series[ch.name]
    assert t[v.argmax()] == 15.03 and max(v) == 1.0
    w.norm_check.setChecked(False)
    w.pause_btn.click()
    assert not w.plot_frozen and not w._paused_data
    assert w._visible_series[ch.name][0][-1] == w._latest_t
    assert vb.viewRange()[0][1] == pytest.approx(w._latest_t)


def test_pause_channel_switch_and_clear_never_pull_live_data(pause_scope):
    w = pause_scope
    other = w.channels["m28_abs"]
    other.buf.append(21.05, 43.0)
    w.pause_btn.click()
    other.buf.append(70.0, 88.0)
    other.tree_item.setCheckState(0, Qt.Checked)
    w.window_combo.setCurrentText("10s")
    w._plot_tick()
    assert w._visible_series[other.name][1].tolist() == [43.0]
    assert w.plot.getViewBox().viewRange()[0] == pytest.approx([19.994, 29.994])
    w._clear_buffers()
    other.buf.append(80.0, 90.0)
    w._update_plot()
    assert w.plot_frozen and not w._hover_series
    w.pause_btn.click()
    assert w._visible_series[other.name][1].tolist() == [90.0]


def test_pause_duplicate_and_out_of_order_host_times(pause_scope):
    w = pause_scope
    ch = w.channels["enc_raw_16"]
    ch.buf.clear()
    for t, v in [(10.0, 1.0), (12.0, 10.0), (11.0, 11.0), (12.0, 98.0), (14.0, 1.0)]:
        ch.buf.append(t, v)
    w._update_plot()
    w.pause_btn.click()
    assert w._visible_series[ch.name][0].tolist() == [10.0, 11.0, 12.0, 12.0, 14.0]
    assert "98.00" in _hover_at(w, 12.0, 97.0)
    assert "10.00" in _hover_at(w, 12.0, 9.0)


def test_decimation_retains_real_extreme_times_and_gaps():
    t = np.cumsum(np.tile([0.001, 0.02, 0.0, 0.008], 100))
    v = np.zeros_like(t)
    v[2], v[3], v[-1] = 95.0, -7.0, 12.0
    x, y = plot.peak_decimate(t, v, 40)
    assert x[y.argmax()] == t[2] and x[y.argmin()] == t[3]
    assert (x[-1], y[-1]) == (t[-1], 12.0)
    assert np.all(x[1:] >= x[:-1])
    v[5] = np.nan
    x, y = plot.peak_decimate(t, v, 40)
    assert np.isnan(y[x == t[5]]).any()


def test_host_clock_origin_excludes_gui_wait(pause_scope):
    w = pause_scope
    w.t0 = None
    before = time.time()
    w._session_rel(time.perf_counter() - 0.5)
    assert before - 0.501 <= w._session_wall_t0 <= time.time() - 0.499

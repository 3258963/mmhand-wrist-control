"""曲线缓存、极值保留、时间轴和暂停读数。"""

from __future__ import annotations

import math
import os
import threading
import time

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QSize, Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import QHeaderView, QLabel, QSizePolicy, QTableWidget, QTableWidgetItem

import wrist.ui.theme as AT

PLOT_GL_OK = False
if os.environ.get("MMHAND_GL") == "1":
    try:
        pg.setConfigOption("useOpenGL", True)
        pg.setConfigOption("enableExperimental", True)
        PLOT_GL_OK = True
        print("[plot] OpenGL 已按 MMHAND_GL=1 启用（实验性）")
    except Exception as exc:
        print(f"[plot] OpenGL 启用失败，回退软件光栅: {exc}")
try:
    PLOT_HZ = float(os.environ.get("MMHAND_PLOT_HZ", "75"))
except ValueError:
    PLOT_HZ = 75.0
PLOT_HZ = max(5.0, min(120.0, PLOT_HZ))
PLOT_INTERVAL_MS = max(1, int(round(1000.0 / PLOT_HZ)))
pg.setConfigOptions(background=AT.T("plot_bg"), foreground=AT.T("plot_fg"), antialias=False)
BUFFER_SECONDS = 120
MAX_RATE_HZ = 160  # ENCODER_RAW 实测约 150Hz，取整留裕量
BUFFER_LEN = BUFFER_SECONDS * MAX_RATE_HZ


class RelativeTimeAxis(pg.AxisItem):
    """每个窗口有自己的会话零点，悬停和刻度共用同一时钟。"""

    absolute = False
    origin = None

    def format_time(self, seconds, *, millis=True):
        if not self.absolute or self.origin is None:
            return f"{seconds:.3f} s"
        whole, ms = divmod(round((self.origin + seconds) * 1000), 1000)
        stamp = time.strftime("%H:%M:%S", time.localtime(whole))
        return f"{stamp}.{ms:03d}" if millis else stamp

    def tickStrings(self, values, scale, spacing):
        if not self.absolute or self.origin is None:
            digits = 3 if spacing < 0.01 else 2
            return [f"{v:.{digits}f}s" for v in values]
        return [self.format_time(v, millis=spacing < 1.0) for v in values]


class RingBuffer:
    """预分配环形缓冲，存一路时间序列。"""

    def __init__(self, capacity: int = BUFFER_LEN):
        self.capacity = capacity
        self.t = np.full(capacity, np.nan)
        self.v = np.full(capacity, np.nan)
        self.head = self.count = 0
        self._unordered_left = 0
        self.revision = 0
        self._lock = threading.Lock()

    def append(self, t: float, value: float) -> None:
        with self._lock:
            if not math.isfinite(t) or (self.count and t < self.t[self.head - 1]):
                self._unordered_left = self.capacity
            elif self._unordered_left:
                self._unordered_left -= 1
            self.t[self.head] = t
            self.v[self.head] = value
            self.head = (self.head + 1) % self.capacity
            self.count = min(self.count + 1, self.capacity)
            self.revision += 1

    def clear(self) -> None:
        with self._lock:
            self.t[:] = np.nan
            self.v[:] = np.nan
            self.head = self.count = self._unordered_left = 0
            self.revision += 1

    def last(self) -> float:
        return float(self.v[self.head - 1]) if self.count else math.nan

    def last_sample(self) -> tuple[float, float]:
        if not self.count:
            return math.nan, math.nan
        i = self.head - 1
        return float(self.t[i]), float(self.v[i])

    def series(self, tail_seconds: float) -> tuple[np.ndarray, np.ndarray]:
        """有序时先定位可见起点，再复制窗口。回放乱序时沿用逐点筛选。"""
        with self._lock:
            h = self.head
            if not self.count:
                return self.t[:0], self.v[:0]
            start = self.t[h - 1] - tail_seconds
            split = self.count == self.capacity and h != 0
            end = self.capacity if self.count == self.capacity and not h else h
            if self._unordered_left:
                t, v = self.t[:end], self.v[:end]
                if split:
                    t = np.concatenate((self.t[h:], t))
                    v = np.concatenate((self.v[h:], v))
                if math.isnan(start):
                    return t.copy(), v.copy()
                keep = t >= start
                return t[keep], v[keep]
            if split and self.t[-1] >= start:
                i = h + self.t[h:].searchsorted(start)
                return (
                    np.concatenate((self.t[i:], self.t[:h])),
                    np.concatenate((self.v[i:], self.v[:h])),
                )
            i = self.t[:end].searchsorted(start)
            return self.t[i:end].copy(), self.v[i:end].copy()


def peak_decimate(t: np.ndarray, v: np.ndarray, max_pts: int):
    """按采样顺序保留各段极值及其原始时间，不能把两点挪到同一个合成时间。"""
    n = t.size
    if n <= max_pts or max_pts < 4:
        return t, v
    step = int(math.ceil(n / max(2, max_pts // 2)))
    if step <= 1:
        return t, v
    m = (n // step) * step
    if m < step * 2:
        return t, v
    block_v = v[:m].reshape(-1, step)
    # 无效点是断线标记。保留原序列，交给绘图层按有限值分段。
    if not np.isfinite(v).all():
        return t, v
    base = np.arange(0, m, step)
    lo = base + block_v.argmin(axis=1)
    hi = base + block_v.argmax(axis=1)
    # 常值段保留两端。前后边界也保留，防止末尾的最新读数被省略。
    hi[lo == hi] += step - 1
    pairs = np.column_stack((np.minimum(lo, hi), np.maximum(lo, hi))).ravel()
    parts = [pairs]
    if pairs[0] != 0:
        parts.insert(0, [0])
    if m < n:
        parts.append(np.arange(m, n))
    elif pairs[-1] != n - 1:
        parts.append([n - 1])
    indices = np.concatenate(parts)
    return t[indices], v[indices]


class Channel:
    """一个可绘制通道：名称 + 环形缓冲 + 曲线对象。"""

    def __init__(self, key: str, name: str, group: str):
        self.key = key
        self.name = name
        self.group = group
        self.color = "#ffffff"
        self.buf = RingBuffer()
        self.curve = None
        self.tree_item = None


class _PausedReadout(QTableWidget):
    """暂停读数占用通道树下方的固定区域，移动游标不改变图区尺寸。"""

    def __init__(self):
        super().__init__(0, 3)
        self.setHorizontalHeaderLabels(["通道", "原值", "采样时间"])
        self.setEditTriggers(QTableWidget.NoEditTriggers)
        self.setSelectionMode(QTableWidget.NoSelection)
        self.setFocusPolicy(Qt.NoFocus)
        self.setShowGrid(False)
        self.setAlternatingRowColors(True)
        self.setWordWrap(False)
        self.setIconSize(QSize(8, 8))
        self.setStyleSheet(
            f"QTableWidget {{ font: 11px '{AT.MONO_FAMILY}'; }}"
            "QHeaderView::section { padding: 3px 2px; font-size: 11px; }"
        )
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.verticalHeader().hide()
        self.verticalHeader().setMinimumSectionSize(18)
        self.verticalHeader().setDefaultSectionSize(22)
        header = self.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.Stretch)
        header.setSectionResizeMode(1, QHeaderView.Fixed)
        header.setSectionResizeMode(2, QHeaderView.Fixed)
        self._channels = ()
        self.setFixedHeight(0)

    def set_channels(self, channels):
        items = tuple(channels)
        if items == self._channels:
            return
        self._channels = items
        self.setColumnWidth(1, 46)
        self.setColumnWidth(2, 82)
        self.setRowCount(len(items))
        for row, (name, color) in enumerate(items):
            label = QTableWidgetItem(name)
            label.setData(Qt.DecorationRole, QColor(color))
            label.setToolTip(name)
            self.setItem(row, 0, label)
            for col in (1, 2):
                cell = QTableWidgetItem("—")
                cell.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.setItem(row, col, cell)
        height = self.horizontalHeader().sizeHint().height() + 2 * self.frameWidth()
        self.setFixedHeight(height + min(len(items), 8) * 22 if items else 0)

    def set_values(self, values):
        if not self._channels:
            return
        metrics = self.fontMetrics()
        for row, (name, _) in enumerate(self._channels):
            for col, text in enumerate(values.get(name, ("—", "—")), 1):
                cell = self.item(row, col)
                if cell.text() != text:
                    cell.setText(text)
                    # 大数或长时间戳只在首次超宽时扩列，不随小数位来回抖动。
                    needed = metrics.horizontalAdvance(text) + 8
                    if needed > self.columnWidth(col):
                        self.setColumnWidth(col, needed)


class _TimedPlotWidget(pg.PlotWidget):
    """主图控件：始终统计 paint 用时（喂给自适应点数阀门）；MMHAND_FPS=1 时每 2s 打印。

    另带一个"贴在图区正中的提示层"：早先用 pg.TextItem 挂在 ViewBox 上，
    位置按数据坐标算，窗口一改大小就漂到图区上沿、被裁成半行（用户看到的
    那两行乱码）。改成子 QLabel + resize 时重新居中，永远压在图区正中间。

    新增：双击事件上抛给 ScopeWindow（加/删水平标记线）。
    """

    _report = os.environ.get("MMHAND_FPS") == "1"
    paint_ema_ms = 0.0
    last_paint_ms = 0.0

    def add_overlay(self, label: QLabel, *, corner=False) -> None:
        label.setParent(self)
        label.setAttribute(Qt.WA_TransparentForMouseEvents, True)
        label.setAlignment(Qt.AlignCenter)
        self._overlays = getattr(self, "_overlays", [])
        self._overlays.append((label, corner))
        self._place_overlays()

    def _place_overlays(self) -> None:
        for lb, corner in getattr(self, "_overlays", ()):
            if lb is None:
                continue
            lb.adjustSize()
            if corner:
                lb.move(max(0, self.width() - lb.width() - 12), 10)
                continue
            lb.move(
                max(0, (self.width() - lb.width()) // 2), max(0, (self.height() - lb.height()) // 2)
            )

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self._place_overlays()

    def mouseDoubleClickEvent(self, ev):  # noqa: N802 (Qt 命名)
        scope = getattr(self, "scope", None)
        handler = getattr(scope, "_on_plot_double_click", None)
        if handler is not None and handler(ev):
            ev.accept()
            return
        super().mouseDoubleClickEvent(ev)

    def leaveEvent(self, ev):  # noqa: N802
        super().leaveEvent(ev)
        scope = getattr(self, "scope", None)
        if scope is not None:
            # 先处理最后一次限流的鼠标事件，避免离开后又出现十字线。
            scope._mouse_proxy.flush()
            scope._hide_hover(keep_readout=True)

    def paintEvent(self, ev):
        t0 = time.perf_counter()
        super().paintEvent(ev)
        dt = (time.perf_counter() - t0) * 1000.0
        self.last_paint_ms = dt
        prev = self.paint_ema_ms
        # 0.9/0.1 指数滑动平均：单帧抖动不参与决策，只反映"现在画一帧要多久"
        self.paint_ema_ms = dt if prev <= 0.0 else prev * 0.9 + dt * 0.1
        if not self._report:
            return
        st = getattr(self, "_fps_state", None)
        if st is None:
            st = self._fps_state = {"n": 0, "sum": 0.0, "max": 0.0, "t": time.perf_counter()}
        st["n"] += 1
        st["sum"] += dt
        if dt > st["max"]:
            st["max"] = dt
        now = time.perf_counter()
        span = now - st["t"]
        if span >= 2.0:
            print(
                f"[fps] 主图 {st['n'] / span:5.1f} FPS  paint 平均 {st['sum'] / st['n']:5.1f} ms  "
                f"峰值 {st['max']:5.1f} ms"
            )
            st.update(n=0, sum=0.0, max=0.0, t=now)

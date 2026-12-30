"""张力观测台，包含三绳反馈、估算和传感器设置。"""

from __future__ import annotations

import math
import time
from collections import deque
from datetime import datetime

import numpy as np
import pyqtgraph as pg
from pyqtgraph import ViewBox
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QScrollArea,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

import wrist.geometry.model as geometry
import wrist.recording.export as exports
import wrist.ui.theme as AT
from wrist.control.coordinates import model_to_ui_torque
from wrist.control.force import F_SENSOR_MIN_N, STALE_MS
from wrist.geometry.model import PITCH, ROLL
from wrist.settings import TENSION_POLL_HZ, TENSION_POLL_HZ_CHOICES
from wrist.ui.observer import TensionEstimatePanel
from wrist.ui.sparkline import Sparkline
from wrist.ui.status import CHC, cable_state, rope_state


class CableCard(QWidget):
    """观测台单缆卡：●C 标题 + CH 来源下拉 + 状态章 + 张力大字（状态着色）
    + 迷你走势 + 零点/去皮小按钮。（力臂/τ 行已删，R 矩阵卡有全表）"""

    def __init__(self, index, parent=None):
        super().__init__(parent)
        self.index = index
        self.setObjectName("card")
        root = QVBoxLayout(self)
        root.setContentsMargins(14, 10, 14, 12)
        root.setSpacing(4)
        head = QHBoxLayout()
        title = QLabel(f'<span style="color:{CHC(index)}">●</span> C{index + 1}')
        title.setTextFormat(Qt.RichText)
        title.setObjectName("cardTitle")
        head.addWidget(title)
        head.addStretch(1)
        self.ch_combo = QComboBox()
        self.ch_combo.addItems([f"CH{n}" for n in range(1, 9)])
        self.ch_combo.setFixedHeight(26)
        self.ch_combo.setMinimumWidth(64)
        head.addWidget(self.ch_combo)
        root.addLayout(head)
        self.chip = QLabel("⚪ 无数据")
        self.chip.setTextFormat(Qt.RichText)
        head.insertWidget(1, self.chip)
        self.value = QLabel("--")
        self.value.setObjectName("bigValue")
        root.addWidget(self.value)
        self.spark = Sparkline(CHC(index))
        self.spark_host = QFrame()
        self.spark_host.setObjectName("sparkHost")
        spark_lay = QHBoxLayout(self.spark_host)
        spark_lay.setContentsMargins(4, 4, 4, 4)
        spark_lay.addWidget(self.spark)
        root.addWidget(self.spark_host, 1)
        btns = QHBoxLayout()
        btns.setSpacing(6)
        self.zero_btn = QPushButton("零点")
        self.zero_btn.setObjectName("ghost")
        self.tare_btn = QPushButton("去皮")
        self.tare_btn.setObjectName("ghost")
        for b in (self.zero_btn, self.tare_btn):
            b.setFixedHeight(24)
            b.setToolTip("零点校准须空载，会覆盖该路标定；去皮随时可做")
            btns.addWidget(b)
        root.addLayout(btns)

    def set_row(self, value_html, hist):
        self.set_value(value_html)
        self.spark.set_data(hist)

    def set_value(self, value_html):
        """只刷张力大字（走势隐藏时 _refresh 走这里，跳过 spark 绘制）。"""
        if self.value.text() != value_html:
            self.value.setText(value_html)


class RTensionWindow(QWidget):
    """显示三缆张力、传感器通道和估算对照。采集独立于曲线刷新。"""

    def __init__(self, scope):
        super().__init__(scope)
        self.scope = scope
        self.setWindowTitle("张力 · R 观测台")
        self.setMinimumSize(1140, 700)
        _avail = QApplication.primaryScreen().availableGeometry()
        self.resize(1140, max(700, min(1023, _avail.height() - 16)))
        self.setWindowFlag(Qt.Window, True)
        self.setStyleSheet(AT.build_dashboard_qss())
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 14, 16, 14)
        root.setSpacing(12)

        # 工具行：串口/波特/连接 + 守卫阈值 + 全部去皮
        bar = QHBoxLayout()
        bar.setSpacing(8)
        w = self.scope
        w.tension_port_combo = QComboBox()
        for pn in w._list_ports():
            w.tension_port_combo.addItem(pn)
        # 默认张力串口：采集盒固定在 COM23
        _i23 = w.tension_port_combo.findText("COM23")
        if _i23 >= 0:
            w.tension_port_combo.setCurrentIndex(_i23)
        w.tension_port_combo.setMinimumWidth(96)
        bar.addWidget(QLabel("串口"))
        bar.addWidget(w.tension_port_combo)
        w.tension_baud_combo = QComboBox()
        for b in (
            "9600",
            "19200",
            "38400",
            "57600",
            "115200",
            "230400",
            "460800",
            "500000",
            "512000",
            "600000",
        ):
            w.tension_baud_combo.addItem(b)
        # 台架曾使用 600000，连接前核对变送器实际设置。
        w.tension_baud_combo.setCurrentText("600000")
        bar.addWidget(w.tension_baud_combo)
        # 串口号/波特率跨重启持久化：回填存档（端口须在当前列表内才生效）+
        # 选择实时镜像（控件每次重建，真身在 scope._tension_link_saved）。
        _sp = w._tension_link_saved.get("port", "")
        if _sp:
            _spi = w.tension_port_combo.findText(_sp)
            if _spi >= 0:
                w.tension_port_combo.setCurrentIndex(_spi)
        _sb = w._tension_link_saved.get("baud", "")
        if _sb:
            w.tension_baud_combo.setCurrentText(_sb)
        w.tension_hz_combo = QComboBox()
        w.tension_hz_combo.setEditable(True)
        for _hz in TENSION_POLL_HZ_CHOICES:
            w.tension_hz_combo.addItem(_hz)
        _sh = w._tension_link_saved.get("hz", "")
        w.tension_hz_combo.setCurrentText(_sh or str(int(TENSION_POLL_HZ)))
        w.tension_hz_combo.setMinimumWidth(76)
        w.tension_hz_combo.setToolTip(
            "张力轮询频率（Hz）。200Hz 已实测可连续运行 30 分钟不掉线；\n"
            "250Hz 需设备通讯速率=1280Hz，实测易导致变送器挂死（要断电恢复）。\n"
            "改完需重新连接生效。"
        )
        bar.addWidget(QLabel("Hz"))
        bar.addWidget(w.tension_hz_combo)
        w.tension_port_combo.currentTextChanged.connect(
            lambda s: w._set_tension_link_saved("port", s)
        )
        w.tension_baud_combo.currentTextChanged.connect(
            lambda s: w._set_tension_link_saved("baud", s)
        )
        w.tension_hz_combo.currentTextChanged.connect(lambda s: w._set_tension_link_saved("hz", s))
        w.tension_btn = QPushButton("连接")
        w.tension_btn.setObjectName("primary")
        w.tension_btn.clicked.connect(w._toggle_tension_port)
        bar.addWidget(w.tension_btn)
        bar.addSpacing(14)
        bar.addWidget(QLabel("松绳N"))
        w.tension_fmin_edit = QLineEdit()
        w.tension_fmin_edit.setPlaceholderText("f_min")
        w.tension_fmin_edit.setFixedWidth(64)
        w.tension_fmin_edit.setInputMethodHints(Qt.ImhDigitsOnly | Qt.ImhLatinOnly)
        bar.addWidget(w.tension_fmin_edit)
        bar.addWidget(QLabel("直停N"))
        w.tension_fmax_edit = QLineEdit()
        w.tension_fmax_edit.setReadOnly(True)
        w.tension_fmax_edit.setToolTip(
            "实际直停上限，请在主窗对应模式中修改。任一缆超出即请求 STOP 断力矩。"
        )
        w.tension_fmax_edit.setFixedWidth(64)
        w.tension_fmax_edit.setInputMethodHints(Qt.ImhDigitsOnly | Qt.ImhLatinOnly)
        bar.addWidget(w.tension_fmax_edit)
        # 守卫阈值跨重启持久化：回填上次存档 + 输入实时镜像（控件每次重建，
        # 文本真身存 scope._tension_guard_saved，随布局 JSON 落盘）。
        w.tension_fmin_edit.setText(w._tension_guard_saved.get("f_min", ""))
        w._publish_limits()
        w.tension_fmin_edit.textChanged.connect(lambda s: w._set_tension_guard_saved("f_min", s))
        bar.addStretch(1)
        self.trend_show = QCheckBox("张力走势")
        self.trend_show.setChecked(w._tension_trend_on)
        self.trend_show.setToolTip(
            "三张缆卡的迷你张力走势显示开关：\n"
            "关 = 只看张力大字（省 GUI 绘制开销），重新勾选即恢复；\n"
            "张力记录/守卫/CSV 均不受影响。选择随布局记住。"
        )
        self.trend_show.toggled.connect(self._on_trend_show)
        bar.addWidget(self.trend_show)
        zero_btn = QPushButton("清零")
        zero_btn.setToolTip(
            "把最新一帧张力记为本地零位：显示/走势变相对值\n（τ 与守卫仍用绝对张力，安全判定不受影响）"
        )
        zero_btn.clicked.connect(w._tension_set_zero)
        bar.addWidget(zero_btn)
        clr_zero_btn = QPushButton("清除零位")
        clr_zero_btn.clicked.connect(w._tension_clear_zero)
        bar.addWidget(clr_zero_btn)
        all_tare = QPushButton("全部去皮")
        all_tare.setToolTip("八路同时去皮归零（0x0026 写 1，需确认）")
        all_tare.clicked.connect(w._tension_all_tare)
        bar.addWidget(all_tare)
        root.addLayout(bar)

        main_row = QHBoxLayout()
        main_row.setSpacing(12)
        left_col = QVBoxLayout()
        left_col.setSpacing(12)
        self.r_card = self._build_r_card()
        left_col.addWidget(self.r_card, 0)
        self._len_card = self._build_length_card()
        left_col.addWidget(self._len_card, 0)
        left_col.addStretch(1)
        left_host = QScrollArea()
        left_host.setWidgetResizable(True)
        left_host.setFrameShape(QFrame.Shape.NoFrame)
        left_host.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_inner = QWidget()
        left_inner.setLayout(left_col)
        left_host.setWidget(left_inner)
        main_row.addWidget(left_host, 0)
        cards = QHBoxLayout()
        cards.setSpacing(12)
        self.cards = []
        for i in range(3):
            card = CableCard(i)
            card.ch_combo.setCurrentIndex(w._tension_ch_map[i] - 1)
            card.ch_combo.currentIndexChanged.connect(
                lambda ch, idx=i: w._set_tension_ch_map(idx, ch + 1)
            )
            card.zero_btn.clicked.connect(
                lambda _=False, idx=i: w._tension_zero_ch(w._tension_ch_map[idx])
            )
            card.tare_btn.clicked.connect(
                lambda _=False, idx=i: w._tension_tare_ch(w._tension_ch_map[idx])
            )
            self.cards.append(card)
            cards.addWidget(card, 1)
        self._apply_trend_visible()  # 按持久化开关初始化走势可见性
        main_row.addLayout(cards, 1)
        # 力状态曲线卡：页1 底部全宽，τ/t 左右并排一行（纵向只占 ~200px）。
        self.force_curve_card = self._build_force_curve_card()

        page1 = QWidget()
        p1 = QVBoxLayout(page1)
        p1.setContentsMargins(2, 10, 2, 0)
        p1.setSpacing(12)
        p1.addLayout(main_row, 3)
        p1.addWidget(self.force_curve_card, 2)

        # 页2：CH1-8 原始（放大）+ 链路/操作语义提示
        page2 = QWidget()
        p2 = QVBoxLayout(page2)
        p2.setContentsMargins(6, 12, 6, 0)
        p2.setSpacing(10)
        self.ch_strip = QLabel("CH1-8 raw：未连接")
        self.ch_strip.setObjectName("muted")
        self.ch_strip.setTextFormat(Qt.RichText)
        self.ch_strip.setWordWrap(True)
        self.ch_strip.setStyleSheet("font-size: 14px;")
        p2.addWidget(self.ch_strip)
        ch_hint = QLabel(
            "通道复核（换接线/疑映射有变时）：\n"
            "停机卸载后逐路核对传感器，确认 C1、C2、C3 的读数和拉力方向。\n\n"
            "三层『清零』语义：清零=仅上位机显示相对值；去皮=变送器侧归零"
            "（改绝对读数，力控运行时勿随手去皮）；零点校准=覆盖该路标定（须空载）。"
        )
        ch_hint.setObjectName("muted")
        ch_hint.setWordWrap(True)
        p2.addWidget(ch_hint)
        p2.addStretch(1)

        self.tabs = QTabWidget()
        self.tabs.addTab(page1, "📊 张力 · R")
        self.tabs.addTab(page2, "🔧 链路 · CH")
        self.estimate_panel = TensionEstimatePanel(w)
        self.tabs.addTab(self.estimate_panel, "张力预估")
        root.addWidget(self.tabs, 1)

        # 常驻底部：链路健康行
        w.tension_status = QLabel("张力：未连接（阈值须实测给定，不设默认）")
        w.tension_status.setObjectName("muted")
        w.tension_status.setWordWrap(True)
        root.addWidget(w.tension_status)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        # 力状态导出跟随原定时器。显示按可见页面和实际经过的时间单独调度。
        self._last_page = None
        self._next_panel = self._next_trend = 0.0
        self._timer.start(16)

    def _on_trend_show(self, on: bool) -> None:
        """缆卡张力走势开关：只控可见性/绘制；张力记录、守卫、数值刷新不受影响。"""
        self._next_trend = 0.0
        self.scope._tension_trend_on = on
        self._apply_trend_visible()
        self.scope._save_layout()

    def _apply_trend_visible(self) -> None:
        for card in self.cards:
            # 藏整框（spark_host）而非只藏线：只藏线会在卡上剩一个空图框。
            card.spark_host.setVisible(self.trend_show.isChecked())

    def closeEvent(self, ev):
        """关窗唯一出口：按钮、右上角 X、主窗级联关闭都走这里。

        泄漏根修之二：只在 _toggle_* 里停表不够——用户点 X 时 Qt 只
        hide()，隐藏窗的 60Hz 定时器继续跑，每开关一轮永久多一个（探针实测：
        X 关 3 轮 → 活动定时器 6→9，实例 3→6）。这里统一停表 + 释放 scope 侧
        控件引用（各消费点已有 None 守卫）+ 销毁实例。
        """
        self._timer.stop()
        w = self.scope
        if getattr(w, "rt_window", None) is self:
            w.rt_window = None
            w.tension_btn = None
            w.tension_status = None
            w.tension_fmin_edit = None
            w.tension_fmax_edit = None
        self.deleteLater()
        super().closeEvent(ev)

    # R 矩阵卡（主角）
    def _build_r_card(self):
        card = QWidget()
        card.setObjectName("card")
        card.setFixedWidth(400)
        box = QVBoxLayout(card)
        box.setContentsMargins(16, 12, 16, 14)
        box.setSpacing(6)

        head = QHBoxLayout()
        title = QLabel("R(θ) 力臂矩阵 · mm")
        title.setObjectName("cardTitle")
        head.addWidget(title)
        head.addStretch(1)
        self.pose_label = QLabel("@ --")
        self.pose_label.setStyleSheet(
            f"color:{AT.T('accent2')}; font-family:'{AT.MONO_FAMILY}'; font-size:13px; font-weight:600;"
        )
        head.addWidget(self.pose_label)
        box.addLayout(head)

        # 位姿大字（扫掠时单窗看全"角度→力臂→张力→力矩"因果链）
        pose_row = QHBoxLayout()
        self.pose_roll = QLabel("ROLL  --")
        self.pose_pitch = QLabel("PITCH --")
        for lbl in (self.pose_roll, self.pose_pitch):
            lbl.setStyleSheet(
                f"font-family:'{AT.MONO_FAMILY}'; font-size:17px; font-weight:700;"
                f"color:{AT.T('accent2')};"
            )
            pose_row.addWidget(lbl)
        pose_row.addStretch(1)
        box.addLayout(pose_row)

        grid = QGridLayout()
        grid.setSpacing(2)
        grid.setContentsMargins(4, 6, 4, 6)
        for col in range(3):
            cap = QLabel(f'<span style="color:{CHC(col)}">●</span> C{col + 1}')
            cap.setTextFormat(Qt.RichText)
            cap.setAlignment(Qt.AlignCenter)
            cap.setObjectName("muted")
            grid.addWidget(cap, 0, col + 1)
        self.r_cells = []
        # 行标签按轴着色（ROLL=accent 蓝 / PITCH=good 绿，粗体）：白天亮环境可读，
        # 与缆卡力臂/τ 行、主面板大字的分轴配色一致。
        for row, (axis, ax_color) in enumerate((("ROLL", AT.T("accent")), ("PITCH", AT.T("good")))):
            lab = QLabel(axis)
            lab.setStyleSheet(f"color:{ax_color}; font-weight:700;")
            grid.addWidget(lab, row + 1, 0)
            cells = []
            for col in range(3):
                cell = QLabel("--")
                cell.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
                cell.setStyleSheet(
                    f"font-family:'{AT.MONO_FAMILY}'; font-size:16px;"
                    f"color:{AT.T('text')}; padding:4px 10px;"
                )
                grid.addWidget(cell, row + 1, col + 1)
                cells.append(cell)
            self.r_cells.append(cells)
        box.addLayout(grid)

        self.r_ref = QLabel(" ")
        self.r_ref.setObjectName("muted")
        self.r_ref.setWordWrap(True)
        box.addWidget(self.r_ref)

        line = QLabel("─" * 44)
        line.setObjectName("muted")
        box.addWidget(line)

        tau_cap = QLabel("<b>力状态 = P·f（两个方向的力矩 + 张紧程度 t）</b>")
        box.addWidget(tau_cap)
        self.rope_badge = QLabel("⚪ 无数据")
        self.rope_badge.setTextFormat(Qt.RichText)
        self.rope_badge.setStyleSheet("font-size:15px; padding:1px 0;")
        box.addWidget(self.rope_badge)
        self.rope_summary = QLabel(" ")
        self.rope_summary.setObjectName("muted")
        box.addWidget(self.rope_summary)
        self._next_badge = 0.0
        tau_row = QHBoxLayout()
        self.tau_roll = QLabel("--")
        self.tau_pitch = QLabel("--")
        for cap, lbl, color in (
            ("τ ROLL", self.tau_roll, AT.T("accent")),
            ("τ PITCH", self.tau_pitch, AT.T("good")),
        ):
            cap_lbl = QLabel(f"<span style='color:{AT.T('muted')}'>{cap}</span>")
            tau_row.addWidget(cap_lbl)
            lbl.setStyleSheet(
                f"font-family:'{AT.MONO_FAMILY}'; font-size:16px;font-weight:700; color:{color};"
            )
            tau_row.addWidget(lbl)
            tau_row.addSpacing(12)
        tau_row.addStretch(1)
        box.addLayout(tau_row)
        t_row = QHBoxLayout()
        self.preload = QLabel("--")
        t_cap = QLabel(f"<span style='color:{AT.T('muted')}'>张紧 t</span>")
        t_row.addWidget(t_cap)
        self.preload.setStyleSheet(
            f"font-family:'{AT.MONO_FAMILY}'; font-size:16px;font-weight:700; color:{CHC(0)};"
        )
        t_row.addWidget(self.preload)
        t_row.addSpacing(12)
        t_row.addStretch(1)
        box.addLayout(t_row)
        # t 的三缆分配（几何唯一分法 f_preload = t·n̂，随位姿实时变）
        self.t_alloc = QLabel(" ")
        self.t_alloc.setObjectName("muted")
        self.t_alloc.setWordWrap(True)
        box.addWidget(self.t_alloc)
        box.addStretch(1)
        note = QLabel("力臂 = −∂l/∂θ，随位姿实时变化；R(0°) 为模型零位参考")
        note.setObjectName("muted")
        box.addWidget(note)
        return card

    # 力状态曲线卡（τ 双向 + 张紧 t，pyqtgraph 带坐标轴 + CSV 导出）
    def _build_force_curve_card(self):
        card = QWidget()
        card.setObjectName("card")
        card.setMaximumHeight(280)
        box = QVBoxLayout(card)
        box.setContentsMargins(16, 12, 16, 12)
        box.setSpacing(6)
        cap_row = QHBoxLayout()
        cap_row.addWidget(QLabel("<b>力状态曲线（τ 双向 + 张紧 t）</b>"))
        self.force_plot_show = QCheckBox("显示曲线")
        self.force_plot_show.setToolTip("隐藏曲线可减少界面绘制。记录与 CSV 导出仍可使用。")
        self.force_plot_show.setChecked(True)
        cap_row.addStretch(1)
        cap_row.addWidget(self.force_plot_show)
        box.addLayout(cap_row)

        fg = AT.T("plot_fg") if AT.T("plot_fg") else AT.T("text")

        def _mk_plot(y_name):
            plt = pg.PlotWidget()
            plt.setBackground("transparent")
            plt.setMouseEnabled(x=True, y=True)
            plt.showGrid(x=True, y=True, alpha=0.25)
            plt.setLabel("left", y_name)
            plt.setLabel("bottom", "时间", units="s")
            # 渲染减压：峰值降采样（clipToView 已撤——与手动 setXRange 组合在
            # 边界帧有裁剪边角，参与"显示不全"）。抗锯齿跟随主图开关。
            pi = plt.getPlotItem()
            pi.setDownsampling(mode="peak")
            plt.setAntialiasing(pg.getConfigOption("antialias"))
            for ax in ("left", "bottom"):
                plt.getAxis(ax).setPen(fg)
                plt.getAxis(ax).setTextPen(fg)
            return plt

        width = 2 if pg.getConfigOption("antialias") else 1
        # 图 1：τ 双向（同单位 mN·m 共轴，双色）
        self._tau_plot = _mk_plot("τ  mN·m")
        self._tau_c_roll = self._tau_plot.plot(
            pen=pg.mkPen(AT.T("accent"), width=width), name="ROLL"
        )
        self._tau_c_pitch = self._tau_plot.plot(
            pen=pg.mkPen(AT.T("good"), width=width), name="PITCH"
        )
        self._tau_plot.addLegend(offset=(8, 8))
        self._tau_plot.setMinimumHeight(110)
        self._t_plot = _mk_plot("t  N")
        self._t_curve = self._t_plot.plot(pen=pg.mkPen(AT.T("accent2"), width=width))
        self._t_plot.setMinimumHeight(110)
        plots_row = QHBoxLayout()
        plots_row.setSpacing(10)
        plots_row.addWidget(self._tau_plot, 3)
        plots_row.addWidget(self._t_plot, 2)
        box.addLayout(plots_row)
        self.force_plot_show.toggled.connect(self._on_force_plot_show)

        # 数据行缓冲：(t_rel, τR, τP, t)，缺量记 NaN；60s @60Hz
        self._force_rows = deque(maxlen=3600)
        self._force_t0 = None
        self._next_force_plot = 0.0
        self._last_force_data = None

        btn_row = QHBoxLayout()
        exp_btn = QPushButton("💾 导出 CSV")
        exp_btn.clicked.connect(self._export_force_rows)
        btn_row.addWidget(exp_btn)
        diag_btn = QPushButton("🔬 诊断 CSV")
        diag_btn.setToolTip(
            "手动导出诊断数据到 run_data/scope_exports/：\n"
            "· 位置模式 → diag_pos_*.csv（角度/目标角/下发 counts/实测 counts，调 PID 用）\n"
            "· 力矩/阻抗 → 逐拍诊断，含前馈、张力目标、反馈收帧与串口写出时间\n"
            "· 张力/张紧 → diag_*.csv（20 Hz）\n"
            "· 混合 → diag_c1_position_*.csv（逐拍）\n"
            "每次起环清空手动导出缓存。3 万行约可存 5 分钟（100 Hz）或 25 分钟（20 Hz）。\n"
            "独立自动记录见 run_data/experiments/，不受上述缓存限制。"
        )
        diag_btn.clicked.connect(lambda: self.scope._export_diag_csv())
        btn_row.addWidget(diag_btn)
        btn_row.addStretch(1)
        note = QLabel(
            "左键拖动=平移/滚轮=缩放（坐标可读）；自动跟随最近 30s；缓冲 60s；NaN=该帧无 n̂/位姿"
        )
        note.setObjectName("muted")
        note.setWordWrap(True)
        btn_row.addWidget(note, 1)
        box.addLayout(btn_row)
        return card

    def _on_force_plot_show(self, on: bool) -> None:
        """显示曲线开关：只控可见性（数据记录/CSV 不受影响）；同时动态切卡
        高度封顶（显示=280 / 隐藏=110），隐藏时不给空卡留 170px 白空间。"""
        self._next_force_plot = 0.0
        self._tau_plot.setVisible(on)
        self._t_plot.setVisible(on)
        self.force_curve_card.setMaximumHeight(280 if on else 110)

    def _export_force_rows(self):
        """力状态历史导出 CSV（t_s, τR, τP, t；NaN 行由 csv 写空）。

        修：`exports.dump_csv` 会自己前置一列 `t_s`，这里不能再写 `t_s`，
        否则表头多一列、各列名整体右移一格（曾导致"τ_roll 读到 τ_pitch"的误判）。
        """
        rows = list(self._force_rows)
        if len(rows) < 2:
            if getattr(self.scope, "tension_status", None) is not None:
                self.scope.tension_status.setText("力状态：还没有数据可导出")
            return
        name = "force_status_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
        path = exports.dump_csv(
            name,
            header=["tau_roll_mNm", "tau_pitch_mNm", "tight_t_N"],
            t=[r[0] for r in rows],
            columns=[[r[1] for r in rows], [r[2] for r in rows], [r[3] for r in rows]],
        )
        msg = (
            f"力状态：已导出 {len(rows)} 行 → {name}"
            if path
            else "力状态：导出失败（路径校验不过）"
        )
        if getattr(self.scope, "tension_status", None) is not None:
            self.scope.tension_status.setText(msg)

    def _record_force(self, now, tau_r, tau_p, t_v):
        """每次定时器触发都记录，即使当前页或曲线不可见。"""
        if self._force_t0 is None:
            self._force_t0 = now
        t_rel = now - self._force_t0
        self._force_rows.append(
            (
                t_rel,
                tau_r if tau_r is not None else math.nan,
                tau_p if tau_p is not None else math.nan,
                t_v if t_v is not None else math.nan,
            )
        )
        if tau_r is not None:
            self._last_force_data = t_rel

    def _update_force_plots(self, now):
        if (
            not self.force_plot_show.isChecked()
            or now < self._next_force_plot
            or self._last_force_data is None
        ):
            return
        self._next_force_plot = now + 1 / 15
        start = max(0.0, self._force_rows[-1][0] - 30.0)
        if self._last_force_data < start:
            self._last_force_data = None  # 最后一个有效点移出后清图一次
        rows = np.asarray(self._force_rows, dtype=float)
        arr = rows[rows[:, 0].searchsorted(start) :]
        t_x = arr[:, 0]
        self._tau_c_roll.setData(t_x, arr[:, 1])
        self._tau_c_pitch.setData(t_x, arr[:, 2])
        self._t_curve.setData(t_x, arr[:, 3])
        for plt, cols in ((self._tau_plot, (1, 2)), (self._t_plot, (3,))):
            vb = plt.getViewBox()
            vb.disableAutoRange(axis=ViewBox.XAxis)
            vb.setXRange(max(0.0, t_x[-1] - 30.0), max(30.0, t_x[-1]), padding=0)
            vb.disableAutoRange(axis=ViewBox.YAxis)
            vals = arr[:, cols].ravel()
            vals = vals[np.isfinite(vals)]
            if vals.size:
                lo, hi = float(vals.min()), float(vals.max())
                pad = max((hi - lo) * 0.1, 1e-6)
            else:
                lo, hi, pad = 0.0, 1.0, 0.0
            vb.setYRange(lo - pad, hi + pad, padding=0)

    # V4 只给出各绳总长，按同一零位比较。
    def _build_length_card(self):
        card = QWidget()
        card.setObjectName("card")
        card.setFixedWidth(400)
        box = QVBoxLayout(card)
        box.setContentsMargins(16, 10, 16, 12)
        box.setSpacing(6)
        head = QHBoxLayout()
        self.len_fold_btn = QPushButton("▾")
        self.len_fold_btn.setFixedSize(28, 22)
        self.len_fold_btn.setToolTip("折叠/展开绳长表（状态随布局记住）")
        self.len_fold_btn.clicked.connect(self._on_len_fold)
        head.addWidget(self.len_fold_btn)
        title = QLabel("绳长 l(θ) · mm")
        title.setObjectName("cardTitle")
        head.addWidget(title)
        head.addStretch(1)
        box.addLayout(head)

        self._len_body = QWidget()
        body = QVBoxLayout(self._len_body)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(6)
        note = QLabel("V4 几何模型 · 以模型双轴 0° 为参考")
        note.setObjectName("muted")
        body.addWidget(note)

        grid = QGridLayout()
        grid.setSpacing(2)
        grid.setContentsMargins(4, 6, 4, 6)
        for col, cap in enumerate(("零位长度", "当前长度", "长度变化")):
            lab = QLabel(cap)
            lab.setObjectName("muted")
            lab.setAlignment(Qt.AlignCenter)
            grid.addWidget(lab, 0, col + 1)
        self.len_cells = []  # [缆][列] -> QLabel
        for i in range(3):
            clab = QLabel(f'<span style="color:{CHC(i)}">●</span> C{i + 1}')
            clab.setTextFormat(Qt.RichText)
            grid.addWidget(clab, i + 1, 0)
            cells = []
            for col in range(3):
                cell = QLabel("--")
                cell.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
                cell.setStyleSheet(
                    f"font-family:'{AT.MONO_FAMILY}'; font-size:14px;"
                    f"color:{AT.T('text')}; padding:3px 8px;"
                )
                grid.addWidget(cell, i + 1, col + 1)
                cells.append(cell)
            self.len_cells.append(cells)
        body.addLayout(grid)

        self.len_ref = QLabel(" ")
        self.len_ref.setObjectName("muted")
        self.len_ref.setWordWrap(True)
        body.addWidget(self.len_ref)
        note2 = QLabel("长度变化 = 当前长度 − 零位长度。正值表示模型绳路变长。")
        note2.setObjectName("muted")
        note2.setWordWrap(True)
        body.addWidget(note2)
        box.addWidget(self._len_body)
        self._apply_len_fold(self.scope._tension_len_folded)
        return card

    def _on_len_fold(self) -> None:
        """绳长卡折叠开关：只控可见性；状态镜像到 scope 并随布局落盘。"""
        folded = not self.scope._tension_len_folded
        self.scope._tension_len_folded = folded
        self._apply_len_fold(folded)
        self.scope._save_layout()

    def _apply_len_fold(self, folded: bool) -> None:
        self._len_body.setVisible(not folded)
        self.len_fold_btn.setText("▸" if folded else "▾")

    def _refresh(self):
        w = self.scope
        now = time.perf_counter()
        last = w._tension_last
        fvals = last[1] if last is not None else None
        stale = last is None or (now - last[0]) * 1000.0 > STALE_MS
        pose = w._r_at_current()
        tau_r_v = tau_p_v = t_v = n = None
        if (
            not stale
            and pose is not None
            and all(math.isfinite(f) and f >= F_SENSOR_MIN_N for f in fvals)
        ):
            _, _, out, roll_rad, pitch_rad = pose
            forces = tuple(max(0.0, v) for v in fvals)
            tau_r_v, tau_p_v = model_to_ui_torque(
                *(1000 * sum(a * f for a, f in zip(row, forces)) for row in out.r_m)
            )
            n = geometry.positive_null_direction(roll_rad, pitch_rad, out_model=out)
            if n is not None:
                t_v = sum(f * k for f, k in zip(forces, n))
        self._record_force(now, tau_r_v, tau_p_v, t_v)

        if not self.isVisible() or self.isMinimized():
            self._last_page = None
            return
        page = self.tabs.currentIndex()
        if page != self._last_page:
            self._last_page = page
            self._next_panel = self._next_trend = self._next_force_plot = self._next_badge = 0.0
        if page == 2:
            self.estimate_panel.refresh(pose)
            return
        if page == 0:
            self._update_force_plots(now)
        if now < self._next_panel:
            return
        self._next_panel = now + (1 / 15 if page == 1 else 0.030)
        if page == 1:
            self._refresh_channels()
            return
        self._refresh_main(now, pose, fvals, stale, tau_r_v, tau_p_v, n, t_v)

    def _refresh_main(self, now, pose, fvals, stale, tau_r_v, tau_p_v, n, t_v):
        w = self.scope
        fmin_eff, fmax_eff, _ok = w._effective_flimits()
        fmin = fmin_eff if fmin_eff > 0 else None
        thresholds = w._tension_limits()
        fmax = thresholds.stop if thresholds else None

        # R(0°) 零位参考是常量（CAD 几何固定），60Hz 每帧算两次纯属浪费 → 实例缓存
        if getattr(self, "_ref_cache", None) is None:
            self._ref_cache = geometry.wrist_eval(0.0, 0.0)
        ref = ref_len = self._ref_cache

        # R 矩阵表（主角）：当前值 + 位姿 + R(0) 参考
        if pose is not None:
            roll_deg, pitch_deg, out, _, _ = pose
            self.pose_label.setText(f"@ {roll_deg:+.1f}° / {pitch_deg:+.1f}°")
            self.pose_roll.setText(f"ROLL {roll_deg:+6.2f}°")
            self.pose_pitch.setText(f"PITCH {pitch_deg:+6.2f}°")
            for row, ax in enumerate((ROLL, PITCH)):
                for col in range(3):
                    self.r_cells[row][col].setText(f"{out.r_m[ax][col] * 1000.0:+8.2f}")
            self.r_ref.setText(
                "R(0°)  roll [{:+7.2f} {:+7.2f} {:+7.2f}]  "
                "pitch [{:+7.2f} {:+7.2f} {:+7.2f}]".format(
                    *(ref.r_m[ROLL][i] * 1000.0 for i in range(3)),
                    *(ref.r_m[PITCH][i] * 1000.0 for i in range(3)),
                )
            )
        else:
            self.pose_label.setText("@ --")
            self.pose_roll.setText("ROLL  --")
            self.pose_pitch.setText("PITCH --")
            for row in range(2):
                for col in range(3):
                    self.r_cells[row][col].setText("--")
            self.r_ref.setText("R(θ)：等待 J16/J17 位姿（未归零或磁编无数据）")

        if not w._tension_len_folded:
            self._refresh_lengths(pose, ref_len)

        draw_trend = self.trend_show.isChecked() and now >= self._next_trend
        if draw_trend:
            self._next_trend = now + 1 / 15
        # 缆卡
        for i, card in enumerate(self.cards):
            # CH 下拉与 scope 映射同步（外部恢复布局时）
            want = w._tension_ch_map[i] - 1
            if card.ch_combo.currentIndex() != want:
                card.ch_combo.blockSignals(True)
                card.ch_combo.setCurrentIndex(want)
                card.ch_combo.blockSignals(False)
            if fvals is None:
                card.set_row(f"<span style='color:{AT.T('dim')}'>--</span>", [])
                card.chip.setText("<span style='color:#8b95a6'>\u26aa 无数据</span>")
                continue
            v_abs = fvals[i]  # 阈值判定用绝对张力（守卫同口径）
            zero = w._tension_zero
            v = v_abs - (zero[i] if zero is not None else 0.0)  # 显示相对值
            if stale:
                color, tag = AT.T("dim"), "（旧）"
            elif fmax is not None and v_abs > fmax:
                color, tag = AT.T("bad"), "（超直停值）"
            elif thresholds and v_abs > thresholds.working:
                color, tag = AT.T("warn"), "（超工作值）"
            elif fmin is not None and v_abs < fmin:
                color, tag = AT.T("warn"), "（松绳）"
            else:
                color, tag = AT.T("text"), ("（相对）" if zero is not None else "")
            value_html = (
                f"<span style='color:{color}'>{v:+7.2f} N</span>"
                f"<span style='color:{AT.T('muted')};font-size:11px'>{tag}</span>"
            )
            if draw_trend:
                card.set_row(value_html, w._tension_hist_disp[i])
            else:
                card.set_value(value_html)  # 走势隐藏：只刷大字，省绘制
            # 逐缆状态章（stale 判无数据与徽章一致；
            # 三处判定统一走 cable_state 共享 0.05N 滞回）
            _st_c, _chip = cable_state(v_abs, fmin, fmax_eff, stale)
            if not stale and thresholds and v_abs > thresholds.stop:
                _chip = "🔴 超直停上限"
            elif not stale and thresholds and v_abs >= thresholds.working:
                _chip = "🟡 达到张力上限"
            card.chip.setText(_chip)

        if tau_r_v is not None:
            self.tau_roll.setText(f"{tau_r_v:+8.1f} mN·m")
            self.tau_pitch.setText(f"{tau_p_v:+8.1f} mN·m")
            if n is not None:
                tb = w._t_bound_note()
                self.preload.setText(f"{t_v:6.2f} N" + (f"  {tb}" if tb else ""))
                self.t_alloc.setText(
                    "t 分配 = t·n̂（几何唯一分法，τ 不变）→ "
                    f"C1 {n[0] * 100:.0f}% · C2 {n[1] * 100:.0f}% · C3 {n[2] * 100:.0f}%"
                    f"　即 t=5N 时 C1={5 * n[0]:.2f} / C2={5 * n[1]:.2f} / C3={5 * n[2]:.2f} N"
                )
            else:
                self.preload.setText("—")
                self.t_alloc.setText("该位姿无全正 n̂：t 不可定义（张紧模式不可用）")
        else:
            self.tau_roll.setText("--")
            self.tau_pitch.setText("--")
            self.preload.setText("--")
            self.t_alloc.setText(" ")

        # 绳状态徽章 + 汇总（15Hz 节流；阈值/恢复标志同源于 effective/控制）
        if now >= self._next_badge:
            self._next_badge = now + 1 / 15
            f_for_state = None if (fvals is None or stale) else fvals
            st, txt = rope_state(
                f_for_state, fmin_eff, fmax_eff, recovery=getattr(w, "_force_recovery", False)
            )
            if thresholds is None:
                txt = "⚠ 张力阈值非法"
            elif f_for_state is not None and thresholds.exceeded(f_for_state):
                txt = "🔴 超直停上限"
            self.rope_badge.setText(f"<b>{txt}</b>")
            if f_for_state is None:
                self.rope_summary.setText(" ")
            else:
                sts = [cable_state(f_for_state[i], fmin, fmax_eff, False)[0] for i in range(3)]
                lo = [i for i in range(3) if sts[i] == "slack"]
                hi = [i for i in range(3) if sts[i] == "over"]
                ok = [i for i in range(3) if sts[i] == "normal"]
                self.rope_summary.setText(
                    "放松：{} ｜ 过紧：{} ｜ 正常：{}".format(
                        "、".join(f"C{i + 1}" for i in lo) or "无",
                        "、".join(f"C{i + 1}" for i in hi) or "无",
                        "、".join(f"C{i + 1}" for i in ok) or "无",
                    )
                )

    def _refresh_lengths(self, pose, ref_len):
        """显示 V4 的总绳长和相对模型零位的变化，单位 mm。"""
        out = pose[2] if pose is not None else None
        valid = out is not None and out.math_valid
        for i, (zero, current, change) in enumerate(self.len_cells):
            base_mm = sum(row[i] for row in ref_len.s_m) * 1000.0
            zero.setText(f"{base_mm:.2f}")
            if valid:
                value_mm = sum(row[i] for row in out.s_m) * 1000.0
                current.setText(f"{value_mm:.2f}")
                change.setText(f"{value_mm - base_mm:+.2f}")
            else:
                current.setText("--")
                change.setText("--")
        self.len_ref.setText("由姿态计算，未测量绳子伸长量。" if valid else "等待 J16/J17 有效姿态")

    def _refresh_channels(self):
        w = self.scope
        # CH1-8 原始条（映射通道着缆色）
        raws = getattr(w, "_tension_raws_last", None)
        if raws is not None:
            parts = []
            for ch in range(1, 9):
                if ch in w._tension_ch_map:
                    ci = w._tension_ch_map.index(ch)
                    parts.append(
                        f"<span style='color:{CHC(ci)};"
                        f"font-weight:600'>CH{ch} {raws[ch - 1]:+d}</span>"
                    )
                else:
                    parts.append(f"CH{ch} {raws[ch - 1]:+d}")
            self.ch_strip.setText("CH:   " + "   ".join(parts))
        else:
            self.ch_strip.setText("CH1-8 raw：未连接")

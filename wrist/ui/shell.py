"""主窗口、两路磁编与三台舵机的显示通道。"""

from __future__ import annotations

import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QTableWidget,
    QTableWidgetItem,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

import wrist.ui.theme as AT
from wrist.channels import WRIST_ENCODERS
from wrist.settings import SERVO_TARGETS
from wrist.ui.plot import PLOT_HZ, Channel, RelativeTimeAxis, _PausedReadout, _TimedPlotWidget
from wrist.ui.status import PALETTE


class ShellMixin:
    def _build_channels(self) -> None:
        for j in WRIST_ENCODERS:
            self.channels[f"enc_raw_{j}"] = Channel(f"enc_raw_{j}", f"J{j:02d} raw", "磁编码器 raw")
        for m in SERVO_TARGETS:
            self.channels[f"m{m}_abs"] = Channel(f"m{m}_abs", f"M{m} ABS", f"M{m} 位置")
            self.channels[f"m{m}_tgt"] = Channel(f"m{m}_tgt", f"M{m} 目标", f"M{m} 位置")
            self.channels[f"m{m}_raw"] = Channel(f"m{m}_raw", f"M{m} 单圈", f"M{m} 位置")
            self.channels[f"m{m}_speed"] = Channel(f"m{m}_speed", f"M{m} 速度", f"M{m} 遥测")
            self.channels[f"m{m}_load"] = Channel(f"m{m}_load", f"M{m} 负载", f"M{m} 遥测")
            self.channels[f"m{m}_current"] = Channel(f"m{m}_current", f"M{m} 电流", f"M{m} 遥测")
            self.channels[f"m{m}_volt"] = Channel(f"m{m}_volt", f"M{m} 电压V", f"M{m} 遥测")
            self.channels[f"m{m}_temp"] = Channel(f"m{m}_temp", f"M{m} 温度℃", f"M{m} 遥测")
        for i in (1, 2, 3):
            self.channels[f"tension_f{i}"] = Channel(f"tension_f{i}", f"C{i} 张力N", "腕部张力")
            self.channels[f"tension_f{i}_tgt"] = Channel(
                f"tension_f{i}_tgt", f"C{i} 张力目标N", "腕部张力"
            )
        self.channels["pose_roll"] = Channel("pose_roll", "ROLL 当前°", "位姿角度")
        self.channels["pose_roll_tgt"] = Channel("pose_roll_tgt", "ROLL 目标°", "位姿角度")
        self.channels["pose_pitch"] = Channel("pose_pitch", "PITCH 当前°", "位姿角度")
        self.channels["pose_pitch_tgt"] = Channel("pose_pitch_tgt", "PITCH 目标°", "位姿角度")
        # 张紧程度 t = f·n̂ 常驻曲线（数据驱动，无需闭环；无 n̂ 位姿记 NaN 断口）
        self.channels["tension_preload"] = Channel("tension_preload", "张紧 t N", "腕部张力")
        # 力控目标/trim 曲线通道（张力·力控模式下绘制目标 vs 实测用）
        for i in (1, 2, 3):
            self.channels[f"force_trim_{i}"] = Channel(f"force_trim_{i}", f"C{i} 位置trim", "力控")
        for i in (1, 2, 3):
            self.channels[f"force_p_{i}"] = Channel(f"force_p_{i}", f"C{i} P项", "力控分解")
            self.channels[f"force_i_{i}"] = Channel(f"force_i_{i}", f"C{i} I项", "力控分解")
            self.channels[f"force_d_{i}"] = Channel(f"force_d_{i}", f"C{i} D项", "力控分解")
            self.channels[f"force_ff_{i}"] = Channel(f"force_ff_{i}", f"C{i} 前馈", "力控分解")
        self.channels["force_tau_roll_tgt"] = Channel(
            "force_tau_roll_tgt", "τ 目标 ROLL N·m", "力控"
        )
        self.channels["force_tau_pitch_tgt"] = Channel(
            "force_tau_pitch_tgt", "τ 目标 PITCH N·m", "力控"
        )
        self.channels["force_tau_roll_meas"] = Channel(
            "force_tau_roll_meas", "τ 实测 ROLL N·m", "力控"
        )
        self.channels["force_tau_pitch_meas"] = Channel(
            "force_tau_pitch_meas", "τ 实测 PITCH N·m", "力控"
        )
        # α 饱和缩放系数（TDA）：1=全力矩，<1=目标不可达被打折（论文 §8.3）
        self.channels["force_alpha"] = Channel("force_alpha", "α 缩放", "力控")

    def _build_ui(self, default_port: str) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)

        bar = QHBoxLayout()
        bar.setSpacing(8)
        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.addItem(default_port)
        for p in self._list_ports():
            if p != default_port:
                self.port_combo.addItem(p)
        self.port_combo.setMinimumWidth(120)
        bar.addWidget(QLabel("串口"))
        bar.addWidget(self.port_combo)
        self.connect_btn = QPushButton("连接")
        self.connect_btn.clicked.connect(self._toggle_connect)
        bar.addWidget(self.connect_btn)
        self.pause_btn = QPushButton("暂停曲线")
        self.pause_btn.setToolTip(
            "冻结主图并显示原始点。移动鼠标，在左侧查看各通道的原值和采样时间。采集、闭环和记录继续运行。"
        )
        self.pause_btn.clicked.connect(self._toggle_pause)
        bar.addWidget(self.pause_btn)
        self.runprio_check = QCheckBox("🔒运行优先")
        self.runprio_check.setChecked(False)
        self.runprio_check.setToolTip(
            "闭环运行时 GUI 降一档（主图 60→30FPS、表格 60→30Hz、观测台 60→30Hz），\n"
            "把线程余量让给 100Hz 控制环。停环自动恢复全速。\n"
            "曲线数据照常全量记录，只降显示刷新率；勾上后控制环时间抖动最小。"
        )
        self.runprio_check.toggled.connect(lambda _c=False: self._apply_run_prio())
        bar.addWidget(self.runprio_check)
        # 只读状态。旧开关一直不参与实际输出，不能让界面暗示可关闭保护。
        self.safety_check = QCheckBox("闭环张力保护")
        self.safety_check.setChecked(True)
        self.safety_check.setEnabled(False)
        self.safety_check.setToolTip(
            "闭环使用绝对张力。达到张力上限时限制收绳，超过直停上限时发送 STOP。\n"
            "缺失反馈的通道无法检测过载。直控点动、回零和手动松绳不受该闭环保护。"
        )
        bar.addWidget(self.safety_check)
        self.clear_btn = QPushButton("清空")
        self.clear_btn.clicked.connect(self._clear_buffers)
        bar.addWidget(self.clear_btn)
        self.export_btn = QPushButton("导出CSV")
        self.export_btn.clicked.connect(self._export_csv)
        bar.addWidget(self.export_btn)
        bar.addStretch(1)

        # 第二行：曲线显示 / 预设 / 独立窗口
        bar2 = QHBoxLayout()
        bar2.setSpacing(8)
        bar2.addWidget(QLabel("窗口"))
        self.window_combo = QComboBox()
        self.window_combo.addItems(["10s", "30s", "60s", "120s"])
        self.window_combo.setCurrentIndex(1)
        bar2.addWidget(self.window_combo)
        bar2.addWidget(QLabel("帧率"))
        self.plot_hz_combo = QComboBox()
        self.plot_hz_combo.addItems(["60", "75", "90"])
        # 环境变量 MMHAND_PLOT_HZ 给了非预设值（如 30）时也如实显示
        _hz_txt = str(int(PLOT_HZ))
        if self.plot_hz_combo.findText(_hz_txt) < 0:
            self.plot_hz_combo.addItem(_hz_txt)
        self.plot_hz_combo.setCurrentText(_hz_txt)
        self.plot_hz_combo.setFixedWidth(64)
        self.plot_hz_combo.setToolTip(
            "主图刷新率上限（FPS）。数据源只有 100Hz（P4 控制周期 10ms）：\n"
            "· 60 = 最省 CPU，一帧约 1.7 个新点\n"
            "· 75 = 默认，一帧约 1.3 个新点\n"
            "· 90 = 接近原生 100Hz，GUI 线程忙时吃不满\n"
            "勾「运行优先」时闭环运行期间减半。改完立即生效，不写存档。"
        )
        self.plot_hz_combo.currentTextChanged.connect(self._set_plot_hz)
        bar2.addWidget(self.plot_hz_combo)
        # 抗锯齿（默认关）：勾上线条明显顺滑，代价是 paint 约 +70%。
        self.aa_check = QCheckBox("抗锯齿")
        self.aa_check.setChecked(False)
        self.aa_check.setToolTip(
            "曲线抗锯齿（默认关）。\n"
            "· 开 = 线条顺滑（高 DPI 下差别明显），但 paint +70%，"
            "帧率高时会掉帧\n"
            "· 关 = 省 CPU，锯齿感重一些\n"
            "只有曲线重绘受影响，数据链不受影响。"
        )
        self.aa_check.toggled.connect(self._set_plot_aa)
        bar2.addWidget(self.aa_check)
        self.xauto_check = QCheckBox("X跟随")
        self.xauto_check.setChecked(True)
        self.xauto_check.setToolTip(
            "X 轴自动跟随最新数据滚动（示波器模式）；取消勾选可手动拖动/缩放"
        )
        bar2.addWidget(self.xauto_check)
        self.yauto_check = QCheckBox("Y自适应")
        self.yauto_check.setChecked(True)
        self.yauto_check.toggled.connect(self._on_yauto_toggled)
        bar2.addWidget(self.yauto_check)
        bar2.addWidget(QLabel("Y限"))
        self._loading_layout = False
        self.ymin_spin = QSpinBox()
        self.ymax_spin = QSpinBox()
        for s, default in ((self.ymin_spin, 0), (self.ymax_spin, 16384)):
            s.setRange(-200000, 200000)
            s.setValue(default)
            s.setFixedWidth(76)
            s.valueChanged.connect(lambda _=0: self._apply_y_limits())
            bar2.addWidget(s)
        self.norm_check = QCheckBox("归一化")
        self.norm_check.setToolTip("每条曲线按窗口内自身 min/max 归一化，解决量纲混画")
        bar2.addWidget(self.norm_check)
        self.abstime_check = QCheckBox("绝对时间")
        self.abstime_check.setToolTip(
            "按本机时间显示，悬停读数精确到毫秒。时间来自上位机收帧或控制计算。"
        )
        self.abstime_check.toggled.connect(self._on_abstime_toggled)
        self.norm_check.toggled.connect(self._plot_options_changed)
        self.window_combo.currentTextChanged.connect(self._plot_options_changed)
        bar2.addWidget(self.abstime_check)
        bar2.addWidget(QLabel("预设"))
        self.preset_combo = QComboBox()
        self.preset_combo.addItems(
            ["自定义", "腕部调试", "混合调试", "腕部磁编 raw", "M27-29遥测", "全清"]
        )
        self.preset_combo.currentIndexChanged.connect(self._apply_preset)
        bar2.addWidget(self.preset_combo)
        self.only_online_check = QCheckBox("只显示在线")
        self.only_online_check.setChecked(False)
        self.only_online_check.toggled.connect(self._refresh_table_visibility)
        bar2.addWidget(self.only_online_check)
        self.theme_combo = QComboBox()
        self.theme_combo.setToolTip(
            "全局配色：切换立即生效并随布局记住\n自定义=逐槽选色（未设槽继承夜间）"
        )
        self.theme_combo.addItems(list(AT.DISPLAY_NAMES.values()))
        self.theme_combo.currentIndexChanged.connect(self._on_theme_selected)
        bar2.addWidget(self.theme_combo)
        bar2.addStretch(1)
        # 带宽指示 + 三个独立窗口按钮移到第一行右侧：第二行加了「帧率/抗锯齿」
        # 后单行放不下（整窗最小宽度会被顶到 1500），拆开两边之后两行都约 1100。
        self.bw_label = QLabel("带宽: 全开")
        bar.addWidget(self.bw_label)
        self.rt_btn = QPushButton("📐 张力·R")
        self.rt_btn.setToolTip("R 矩阵 + 腱张力代理量（负载/电流/电压/温度）独立窗口")
        self.rt_btn.clicked.connect(self._toggle_rt_window)
        bar.addWidget(self.rt_btn)
        self.watch_btn = QPushButton("🪟 参数窗")
        self.watch_btn.setToolTip("打开独立参数监视窗口（右键删除块/下拉添加/可置顶）")
        self.watch_btn.clicked.connect(self._toggle_watch_window)
        bar.addWidget(self.watch_btn)
        self.servo_info_btn = QPushButton("🔧 舵机信息")
        self.servo_info_btn.setToolTip(
            "打开舵机信息窗：M27-M29 的 ABS/raw/速度/负载/电流/电压/温度，\n"
            "以及会话逻辑行程 min..max（点「读取行程」向 P4 请求）。\n"
            "可导出 CSV。舵机 EEPROM 里的 P/D/I/力矩限制需要固件支持（暂无）。"
        )
        self.servo_info_btn.clicked.connect(self._toggle_servo_info_window)
        bar.addWidget(self.servo_info_btn)

        bar_host = QWidget()
        bar_host.setObjectName("toolbar")
        bar_v = QVBoxLayout(bar_host)
        bar_v.setContentsMargins(0, 0, 0, 0)
        bar_v.setSpacing(6)
        bar_v.addLayout(bar)
        bar_v.addLayout(bar2)
        root_layout.addWidget(bar_host)

        # 中部：通道树 + 曲线
        splitter = QSplitter(Qt.Horizontal)
        root_layout.addWidget(splitter, 1)

        tree_wrap = QVBoxLayout()
        self.tree_search = QComboBox()
        self.tree_search.setEditable(True)
        self.tree_search.setInsertPolicy(QComboBox.NoInsert)
        self.tree_search.lineEdit().setPlaceholderText("搜索通道…")
        self.tree_search.lineEdit().textChanged.connect(self._filter_tree)
        tree_wrap.addWidget(self.tree_search)
        self.tree = QTreeWidget()
        self.tree.setHeaderLabel("通道（勾选上曲线，双击换色）")
        self.tree.setMinimumWidth(180)
        groups = {}
        color_i = 0
        for ch in self.channels.values():
            if ch.group not in groups:
                g = QTreeWidgetItem([ch.group])
                g.setFlags(g.flags() | Qt.ItemIsAutoTristate | Qt.ItemIsUserCheckable)
                g.setCheckState(0, Qt.Unchecked)
                self.tree.addTopLevelItem(g)
                groups[ch.group] = g
            item = QTreeWidgetItem([ch.name])
            item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
            item.setCheckState(0, Qt.Unchecked)
            item.setData(0, Qt.UserRole, ch.key)
            ch.color = PALETTE[color_i % len(PALETTE)]
            color_i += 1
            groups[ch.group].addChild(item)
            ch.tree_item = item
        self.tree.itemChanged.connect(self._on_tree_changed)
        self.tree.itemDoubleClicked.connect(self._on_tree_double_click)
        tree_wrap.addWidget(self.tree, 1)
        self.paused_text = QLabel("主图已暂停 · 移入曲线查读数")
        self.paused_text.setObjectName("plotHint")
        self.paused_text.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self._pause_readout = _PausedReadout()
        self._pause_cursor_s = None
        for widget in (self.paused_text, self._pause_readout):
            tree_wrap.addWidget(widget)
            widget.hide()
        tree_host = QWidget()
        tree_host.setLayout(tree_wrap)
        splitter.addWidget(tree_host)

        self.time_axis = RelativeTimeAxis(orientation="bottom")
        self.plot = _TimedPlotWidget(axisItems={"bottom": self.time_axis})
        self.plot.setMinimumWidth(460)
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        _pi = self.plot.getPlotItem()
        _pi.setDownsampling(mode="peak")
        _pi.setClipToView(True)
        self.plot.setAntialiasing(False)
        self.legend = self.plot.addLegend(offset=(10, 10))
        self._style_legend()
        self.plot.setLabel("bottom", "时间")
        self.plot.getPlotItem().showButtons()
        # 无曲线提示：勾选为空时给出可操作的指引
        self.empty_plot_text = QLabel(
            "曲线区为空：在左侧通道树勾选通道，或用工具栏「预设」一键加载"
        )
        self.empty_plot_text.setObjectName("plotHint")
        self.plot.add_overlay(self.empty_plot_text)
        self.plot.scope = self  # 双击事件回抛（加/删水平标记线）
        self.vLine = pg.InfiniteLine(angle=90, movable=False, pen="#888")
        self.hLine = pg.InfiniteLine(angle=0, movable=False, pen="#888")
        self.plot.addItem(self.vLine, ignoreBounds=True)
        self.plot.addItem(self.hLine, ignoreBounds=True)
        # 十字线画在数据下方，扫过水平段时不把原曲线涂成灰色。
        self.hLine.setZValue(-1)
        self.vLine.setZValue(-1)
        self.vLine.hide()
        self.hLine.hide()
        # 悬停时高亮的"最近采样点"（每条可见曲线一个，颜色同曲线）
        self._hover_dots = pg.ScatterPlotItem(size=7, pen=pg.mkPen(None))
        self._hover_dots.setZValue(96)
        self.plot.addItem(self._hover_dots, ignoreBounds=True)
        # 数值浮层：子 QLabel 贴着鼠标走，比 pg.TextItem 清晰（不受数据坐标缩放）
        self._hover_tip = QLabel(self.plot)
        self._hover_tip.setObjectName("plotTip")
        self._hover_tip.setAttribute(Qt.WA_TransparentForMouseEvents, True)
        self._hover_tip.hide()
        self.plot.getViewBox().sigRangeChanged.connect(self._on_plot_range_changed)
        self._h_markers = []  # 双击加的水平标记线
        self._series_color = {}  # 通道名 → 颜色（浮层/高亮点用）
        # 鼠标移动事件每秒可达上百次：限流到 30Hz，避免每个事件都全量扫曲线。
        self._mouse_proxy = pg.SignalProxy(
            self.plot.scene().sigMouseMoved,
            rateLimit=30,
            delay=0.04,
            slot=lambda evt: self._on_plot_mouse_moved(evt[0]),
        )
        splitter.addWidget(self.plot)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        panel_scroll = QScrollArea()
        panel_scroll.setWidget(self._build_control_panel())
        panel_scroll.setWidgetResizable(True)
        panel_scroll.setMinimumWidth(640)
        panel_scroll.setMaximumWidth(760)
        panel_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        splitter.addWidget(panel_scroll)

        # 底部：数值表
        tables = QSplitter(Qt.Horizontal)
        self.enc_table = QTableWidget(len(WRIST_ENCODERS), 4)
        self.enc_table.setHorizontalHeaderLabels(["通道", "raw", "角度°", "在线"])
        self.enc_table.verticalHeader().setVisible(False)
        self.enc_table.setEditTriggers(QTableWidget.NoEditTriggers)
        _enc_hdr = self.enc_table.horizontalHeader()
        _enc_hdr.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        for _c in range(1, 4):
            _enc_hdr.setSectionResizeMode(_c, QHeaderView.Stretch)
        enc_row_names = {16: "J16 ROLL", 17: "J17 PITCH"}
        for r, j in enumerate(WRIST_ENCODERS):
            self.enc_table.setItem(r, 0, QTableWidgetItem(enc_row_names[j]))
            for c in range(1, 4):
                self.enc_table.setItem(r, c, QTableWidgetItem("-"))
        tables.addWidget(self.enc_table)

        self.servo_table = QTableWidget(len(SERVO_TARGETS), 11)
        self.servo_table.setHorizontalHeaderLabels(
            [
                "电机",
                "ABS",
                "ABS最小",
                "ABS最大",
                "单圈",
                "速度",
                "负载",
                "电流",
                "电压V",
                "温度℃",
                "在线",
            ]
        )
        self.servo_table.verticalHeader().setVisible(False)
        self.servo_table.setEditTriggers(QTableWidget.NoEditTriggers)
        # 11 列按内容宽 + 最后一列吃掉余量：不再让「电压/温度/在线」被窗口边缘裁掉
        _srv_hdr = self.servo_table.horizontalHeader()
        _srv_hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        for r, m in enumerate(SERVO_TARGETS):
            self.servo_table.setItem(r, 0, QTableWidgetItem(f"M{m}"))
            for c in range(1, 11):
                self.servo_table.setItem(r, c, QTableWidgetItem("-"))
        tables.addWidget(self.servo_table)
        tables.setStretchFactor(0, 3)
        tables.setStretchFactor(1, 2)
        root_layout.addWidget(tables)

        sb = QStatusBar()
        self.setStatusBar(sb)
        self.status_label = QLabel("未连接")
        sb.addWidget(self.status_label)
        self.rate_label = QLabel("")
        sb.addPermanentWidget(self.rate_label)

    PRESETS = {
        "腕部调试": [
            "enc_raw_16",
            "enc_raw_17",
            "m27_abs",
            "m28_abs",
            "m29_abs",
            "m27_tgt",
            "m28_tgt",
            "m29_tgt",
            "tension_f1",
            "tension_f2",
            "tension_f3",
            "tension_preload",
            "tension_f1_tgt",
            "tension_f2_tgt",
            "tension_f3_tgt",
            "force_tau_roll_tgt",
            "force_tau_pitch_tgt",
            "force_tau_roll_meas",
            "force_tau_pitch_meas",
            "force_alpha",
            "force_trim_1",
            "force_trim_2",
            "force_trim_3",
        ],
        "混合调试": [
            "pose_roll",
            "pose_roll_tgt",
            "pose_pitch",
            "pose_pitch_tgt",
            "tension_f1",
            "tension_f1_tgt",
            "m27_tgt",
            "m28_tgt",
            "m29_tgt",
            "force_trim_1",
            "force_trim_2",
            "force_trim_3",
        ],
        "腕部磁编 raw": [f"enc_raw_{j}" for j in WRIST_ENCODERS],
        "M27-29遥测": [f"m{m}_{f}" for m in SERVO_TARGETS for f in ("temp", "volt", "load")],
        "全清": [],
    }

    def _apply_preset(self, index: int) -> None:
        name = self.preset_combo.currentText()
        keys = self.PRESETS.get(name)
        if keys is None:
            return
        if name == "混合调试":
            role = f"tension_f{self._hybrid_return_index + 1}"
            keys = [
                role if key == "tension_f1" else f"{role}_tgt" if key == "tension_f1_tgt" else key
                for key in keys
            ]
        for ch in self.channels.values():
            ch.tree_item.setCheckState(0, Qt.Checked if ch.key in keys else Qt.Unchecked)

    def _filter_tree(self, text: str) -> None:
        text = text.strip().lower()
        for ch in self.channels.values():
            hide = bool(text) and text not in ch.name.lower() and text not in ch.group.lower()
            ch.tree_item.setHidden(hide)
        for i in range(self.tree.topLevelItemCount()):
            group = self.tree.topLevelItem(i)
            has_visible = any(not group.child(j).isHidden() for j in range(group.childCount()))
            group.setHidden(bool(text) and not has_visible)
            group.setExpanded(not text or has_visible)

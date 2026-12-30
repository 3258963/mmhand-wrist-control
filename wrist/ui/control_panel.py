"""六种模式共用的参数区和模式切换。"""

from __future__ import annotations

from collections import deque

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

import wrist.settings as settings
import wrist.tuning.hybrid as hybrid_autotune
import wrist.tuning.tension as wrist_autotune
from wrist.channels import MOTOR_FOR_CABLE
from wrist.control.force import WristForceV2State, WristTensionState
from wrist.control.hybrid import C1TensionState
from wrist.control.impedance import RateFilter
from wrist.control.position import SERVO_LEAD_GAIN_S, WristPidState
from wrist.feedback.snapshot import POSE_MAX_S
from wrist.modes import FORCE_MODES, MODES, TORQUE_MODES
from wrist.settings import SERVO_MAX_COUNTS_PER_S, SERVO_TARGETS, TAU_TRIM_MAX

_LABEL_WIDTH = 76
_FIELD_WIDTH = 90
_FIELD_GAP = 6
_PAIRS = 3


def _parameter_grid() -> QGridLayout:
    """每行最多放三组标签与输入框，各行使用一致的列宽。"""
    grid = QGridLayout()
    grid.setContentsMargins(0, 0, 0, 0)
    grid.setHorizontalSpacing(_FIELD_GAP)
    grid.setVerticalSpacing(_FIELD_GAP)
    for pair in range(_PAIRS):
        grid.setColumnMinimumWidth(2 * pair, _LABEL_WIDTH)
        grid.setColumnMinimumWidth(2 * pair + 1, _FIELD_WIDTH)
    grid.setColumnStretch(_PAIRS * 2, 1)
    return grid


def _add_field_at(grid: QGridLayout, row: int, pair: int, text: str, widget: QWidget) -> None:
    col = 2 * pair
    if not text:
        grid.addWidget(widget, row, col, 1, 2)
        return
    label = QLabel(text)
    label.setMinimumWidth(_LABEL_WIDTH)
    label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
    grid.addWidget(label, row, col)
    grid.addWidget(widget, row, col + 1)


def _add_field(grid: QGridLayout, pair: int, text: str, widget: QWidget) -> QGridLayout:
    _add_field_at(grid, 0, pair, text, widget)
    return grid


class ControlPanelMixin:
    def _build_closed_loop_panel(self) -> QWidget:
        """按显示顺序创建各模式的参数区，最后根据当前模式切换可见性。"""
        box = QGroupBox("负反馈闭环 ROLL/PITCH")
        box.setObjectName("clPanel")
        layout = QVBoxLayout(box)
        layout.setContentsMargins(12, 8, 12, 10)
        layout.setSpacing(8)

        self._build_mode_selector(layout)
        self._build_angle_targets(layout)
        self._build_position_fields(layout)
        self._build_torque_fields(layout)
        self._build_impedance_fields(layout)
        self._build_tension_gains(layout)
        self._build_tension_targets(layout)
        self._build_hybrid_fields(layout)
        self._build_preload_fields(layout)
        self._build_travel_limits(layout)
        self._build_lead_fields(layout)
        self._build_tension_limits(layout)
        self._build_recording_and_status(layout)
        self._apply_cl_mode_visibility()
        for _name in (
            "_cl_loop_row_w",
            "_cl_tension_row_w",
            "_cl_flim_row_w",
            "_cl_step_row_w",
            "_cl_tgt_row_w",
            "_cl_c1_position_row_w",
        ):
            _w = getattr(self, _name, None)
            if _w is None:
                continue
            try:
                _need = _w.layout().sizeHint().width()
                if _need > 0:
                    _w.setMinimumWidth(_need)
            except (AttributeError, RuntimeError):
                pass
        return box

    def _build_mode_selector(self, layout: QVBoxLayout) -> None:
        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel("模式"))
        self.cl_mode_combo = QComboBox()
        for mode in MODES:
            self.cl_mode_combo.addItem(mode.label, mode.key)
        self.cl_mode_combo.setToolTip(
            "位置跟踪两轴角度。张力直接指定每根绳的目标。张紧沿当前零空间分配预紧量。\n"
            "力矩将两轴力矩分配成三路张力。阻抗先按角度和速度求力矩，再做分配。\n"
            "混合控制用一根复位绳跟踪张力，其余两根绳控制姿态。切换模式会先停环。"
        )
        self.cl_mode_combo.currentIndexChanged.connect(self._on_cl_mode_changed)
        mode_row.addWidget(self.cl_mode_combo, 1)
        layout.addLayout(mode_row)
        self._cl_mode = "position"
        self._force_state = WristForceV2State()  # 力矩模式（v2）
        self._tension_state = WristTensionState()  # 张力模式
        self._c1_position_state = C1TensionState()
        self._c1_angle_state = WristPidState()
        self._hybrid_return_index = 0
        self._c1_position_params = None
        self._c1_cmd_tgt = None
        self._pose_command = None
        self._pos_pid_state = WristPidState()  # 位置环 PID 状态（两种结构共用）
        self._diag_rows = deque(maxlen=30000)  # 力控/张力：位姿+张力+τ+trim
        self._pos_diag_rows = deque(maxlen=30000)  # 位置：位姿+目标+目标counts+实测
        self._c1_diag_rows = deque(maxlen=30000)
        self._force_base = None  # 进入力控时刻的电机位置基准
        self._force_trim = [0.0, 0.0, 0.0]  # 上次发送的 trim（变更抑制用）
        self._tau_trim = [0.0, 0.0]  # 力矩修正（慢积分外环）的修正量 [N·m]
        self._imp_rate = RateFilter(tau_s=0.03, dt_max=POSE_MAX_S)
        self._imp_omega = (0.0, 0.0)
        self._imp_d_tau = (0.0, 0.0)
        self._auto_t0_pc = None  # 自动调参起点（perf_counter）
        self._force_need_send = False  # 重入首拍强制下发 base（防目标跳变）

        self.cl_roll_now = QLabel("ROLL  --.--°→--.--°")
        self.cl_roll_now.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: #64b5f6; padding: 1px;"
        )
        layout.addWidget(self.cl_roll_now)
        self.cl_pitch_now = QLabel("PITCH --.--°→--.--°")
        self.cl_pitch_now.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: #81c784; padding: 1px;"
        )
        layout.addWidget(self.cl_pitch_now)

    def _build_angle_targets(self, layout: QVBoxLayout) -> None:
        self._cl_tgt_row_w = QWidget()  # 容器：力控模式下整行隐藏
        tgt_box = QVBoxLayout(self._cl_tgt_row_w)
        tgt_box.setContentsMargins(0, 0, 0, 0)
        tgt_box.setSpacing(4)

        # 行1：目标角 + 分轴闭环开关
        self.cl_edits["roll_tgt"] = self._cl_edit("ROLL目标°")
        self.cl_edits["pitch_tgt"] = self._cl_edit("PITCH目标°")
        # 分轴闭环开关：取消勾选的轴其系数列整体置零（前馈+校正都不作用）
        self.cl_roll_check = QCheckBox("ROLL环")
        self.cl_roll_check.setChecked(True)
        self.cl_roll_check.setToolTip("取消后不主动控制 ROLL。阻抗与力矩模式保留共同预紧。")
        self.cl_pitch_check = QCheckBox("PITCH环")
        self.cl_pitch_check.setChecked(True)
        self.cl_pitch_check.setToolTip("取消后不主动控制 PITCH。阻抗与力矩模式保留共同预紧。")
        r1 = _parameter_grid()
        _add_field(r1, 0, "ROLL目标", self.cl_edits["roll_tgt"])
        _add_field(r1, 1, "PITCH目标", self.cl_edits["pitch_tgt"])
        _axis_chk = QHBoxLayout()
        _axis_chk.setSpacing(10)
        _axis_chk.addWidget(self.cl_roll_check)
        _axis_chk.addWidget(self.cl_pitch_check)
        _axis_chk.addStretch(1)
        # 力矩模式隐藏角度目标框，但仍需能看到和更改参与轴。
        layout.addLayout(_axis_chk)
        for check in (self.cl_roll_check, self.cl_pitch_check):
            check.toggled.connect(self._axis_selection_changed)
        tgt_box.addLayout(r1)

        self.sweep_check = QCheckBox("扫掠")
        self.sweep_check.setToolTip(
            "闭环运行中让目标按所选轴自动摆正弦（目标框被自动改写）。\n"
            "· 单轴：该轴目标 = 幅值·sin(2πft)\n"
            "· 双轴正弦：ROLL/PITCH 同时按各自幅值同相位摆（中心见「过零对称」）\n"
            "位置模式与阻抗模式都能用（阻抗的输入就是目标角 q*）。"
        )
        self.sweep_check.toggled.connect(self._on_sweep_toggled)
        self.sweep_axis = QComboBox()
        self.sweep_axis.addItems(["ROLL", "PITCH", "双轴正弦"])
        self.sweep_axis.setMinimumWidth(92)
        self.sweep_axis.currentIndexChanged.connect(self._on_sweep_axis_changed)
        self.sweep_freq = QDoubleSpinBox()
        self.sweep_freq.setRange(0.01, 5.0)
        self.sweep_freq.setDecimals(2)
        self.sweep_freq.setValue(0.2)
        self.sweep_freq.setSuffix(" Hz")
        self.sweep_freq.setMinimumWidth(84)
        self.sweep_freq.setToolTip(
            "正弦频率 [Hz]，0.01~5。\n"
            "· 0.05~0.2 Hz 看低频跟随；\n"
            "· 0.5 Hz 以上逐步逼近带宽极限（幅度会缩、相位会滞后）。"
        )
        r2 = _parameter_grid()
        _add_field(r2, 0, "", self.sweep_check)
        _add_field(r2, 1, "轴", self.sweep_axis)
        _add_field(r2, 2, "频率", self.sweep_freq)
        tgt_box.addLayout(r2)

        # 行3：两轴幅值 + 过零对称
        self.sweep_amp = QDoubleSpinBox()
        self.sweep_amp.setRange(0.5, 90.0)
        self.sweep_amp.setDecimals(1)
        self.sweep_amp.setValue(10.0)
        self.sweep_amp.setSuffix("°")
        self.sweep_amp.setMinimumWidth(76)
        self.sweep_amp.setToolTip(
            "ROLL 幅值（峰）°：单轴/双轴都用它。\n"
            "超过「限幅°」时按限幅截断；峰值角速度 = 幅值×2πf。"
        )
        self.sweep_amp_p = QDoubleSpinBox()
        self.sweep_amp_p.setRange(0.5, 90.0)
        self.sweep_amp_p.setDecimals(1)
        self.sweep_amp_p.setValue(5.0)
        self.sweep_amp_p.setSuffix("°")
        self.sweep_amp_p.setMinimumWidth(76)
        self.sweep_amp_p.setToolTip(
            "PITCH 幅值（峰）°：只在「双轴正弦」时用；\n"
            "两轴同相位：roll = 中心 + A_r·sin(2πft)，pitch = 中心 + A_p·sin(2πft)。"
        )
        self.sweep_center0 = QCheckBox("过零对称")
        self.sweep_center0.setChecked(True)
        self.sweep_center0.setToolTip(
            "双轴正弦专用：勾上后中心强制为 (0,0)，目标在 ±幅值 之间往返（正负都到）。\n"
            "取消则用两个目标框里的值当中心（可做偏置扫掠，如中心 +5°）。"
        )
        self.sweep_center0.toggled.connect(lambda _=False: self._sweep_seed())
        r3 = _parameter_grid()
        _add_field(r3, 0, "幅值 ROLL", self.sweep_amp)
        _add_field(r3, 1, "幅值 PITCH", self.sweep_amp_p)
        _add_field(r3, 2, "", self.sweep_center0)
        # 右侧「生效：…」实时提示（去掉波形选择后仍保留，方便一眼确认参数）
        self.sweep_active_label = QLabel("")
        self.sweep_active_label.setObjectName("muted")
        self.sweep_active_label.setWordWrap(True)
        self.sweep_freq.valueChanged.connect(lambda _=0: self._sync_sweep_widgets())
        self.sweep_amp.valueChanged.connect(lambda _=0: self._sync_sweep_widgets())
        self.sweep_amp_p.valueChanged.connect(lambda _=0: self._sync_sweep_widgets())
        tgt_box.addLayout(r3)
        tgt_box.addWidget(self.sweep_active_label)  # 独占一行，不被列宽夹
        layout.addWidget(self._cl_tgt_row_w)
        self._sync_sweep_widgets()
        self._sweep_phase = 0.0  # 正弦相位（勾选时刻起算）
        self._sweep_center = (0.0, 0.0)  # 双轴正弦的中心（勾选时的目标框）
        self._sweep_timer = QTimer(self)
        self._sweep_timer.setInterval(50)  # 20Hz 推进波形
        self._sweep_timer.timeout.connect(self._sweep_tick)
        self._sweep_timer.start()

    def _build_position_fields(self, layout: QVBoxLayout) -> None:
        self._cl_gain_vals = {m: (0.0, 0.0) for m in SERVO_TARGETS}  # (ROLL系数, PITCH系数)

        self._cl_par_row_w = QWidget()  # 容器：力控模式下隐藏
        par_box = QVBoxLayout(self._cl_par_row_w)
        par_box.setContentsMargins(0, 0, 0, 0)
        par_box.setSpacing(4)
        self.cl_edits["kp"] = self._cl_edit("比例增益（关节角域，无量纲）", text="0.6")
        self.cl_edits["ki"] = self._cl_edit(
            "角度积分增益，单位 1/s。设为 0 关闭积分，积分贡献受角度限幅约束。", text="0"
        )
        self.cl_edits["kd"] = self._cl_edit(
            "微分增益，单位 s。对反馈角度求导，避免目标跳变直接产生微分尖峰。", text="0"
        )
        self.cl_ff_check = QCheckBox("前馈")
        self.cl_ff_check.setChecked(True)
        self.cl_ff_check.setToolTip(
            "勾选 = 启用绳长前馈（按右边 k_ff 缩放）；\n"
            "取消 = 纯 PID（前馈整项不参与，k_ff 框失效）。"
        )
        self.cl_edits["k_ff"] = self._cl_edit(
            "绳长前馈系数 0~1。按此比例将当前姿态到目标姿态的模型绳长差换成电机计数。", text="0.3"
        )
        p1 = _parameter_grid()
        _add_field(p1, 0, "Kp", self.cl_edits["kp"])
        _add_field(p1, 1, "Ki", self.cl_edits["ki"])
        _add_field(p1, 2, "Kd", self.cl_edits["kd"])
        par_box.addLayout(p1)

        self.cl_edits["deadband"] = self._cl_edit("死区°", text="0.3")
        self.cl_edits["limit"] = self._cl_edit(
            "目标角限幅°：位置模式只允许目标角落在 ±本值（实测角不受此限）。\n"
            "· 位置目标仍受模型角度范围约束。\n"
            "· 力封闭按实测姿态判断，保留关节行程、正张力和病态保护。\n"
            "· 力控四模式（张力/力矩/张紧/阻抗）不读这个框。",
            text="25",
        )
        self.cl_edits["max_step_r"] = self._cl_edit(
            "ROLL 轴每拍限幅 [counts/拍]：把 ROLL 的前馈+PI 贡献单独钳住。\n"
            "0 = 不用分轴限幅（仍受下面「每拍限幅」约束）。",
            text="0",
        )
        self.cl_edits["max_step_p"] = self._cl_edit(
            "PITCH 轴每拍限幅 [counts/拍]：pitch 的 J 约为 roll 的 2.4 倍，\n"
            "同样 counts 下角度更小，可单独给大一点。0 = 不用分轴限幅。",
            text="0",
        )
        p2 = _parameter_grid()
        _add_field(p2, 0, "", self.cl_ff_check)
        _add_field(p2, 1, "前馈系数", self.cl_edits["k_ff"])
        _add_field(p2, 2, "死区°", self.cl_edits["deadband"])
        par_box.addLayout(p2)
        p3 = _parameter_grid()
        _add_field(p3, 0, "限幅°", self.cl_edits["limit"])
        _add_field(p3, 1, "ROLL每拍", self.cl_edits["max_step_r"])
        _add_field(p3, 2, "PITCH每拍", self.cl_edits["max_step_p"])
        par_box.addLayout(p3)
        layout.addWidget(self._cl_par_row_w)

        self._cl_step_row_w = QWidget()
        _step_v = QVBoxLayout(self._cl_step_row_w)
        _step_v.setContentsMargins(0, 0, 0, 0)
        self.cl_edits["max_step_f"] = self._cl_edit(
            "限制位置领先量（目标相对实测位置的偏差，单位 counts）。\n"
            f"M27 历史粗估速度 ≈ {SERVO_LEAD_GAIN_S:g} × 领先量 counts/s，"
            f"固件限速 {SERVO_MAX_COUNTS_PER_S:g} counts/s。\n"
            "负载、时延和电机差异会影响实际速度。该估算仅作提示。\n"
            "逐缆填写：可填 1 个数（三缆共用）或 3 个数"
            "（逗号分隔，按 C1,C2,C3），例如 `34,34,20`。\n"
            "原因：某根缆的导管更涩/更松时，允许它单独走快一点。",
            text="20",
        )
        s1 = _parameter_grid()
        _add_field(s1, 0, "每拍限幅", self.cl_edits["max_step_f"])
        step_hint = QLabel("counts/拍（控制频率 100Hz）")
        step_hint.setObjectName("muted")
        s1.addWidget(step_hint, 0, 2, 1, 5)
        _step_v.addLayout(s1)
        layout.addWidget(self._cl_step_row_w)

        self._cl_model_row_w = QWidget()  # 容器：力控模式下隐藏
        model_row = QHBoxLayout(self._cl_model_row_w)
        model_row.setContentsMargins(0, 0, 0, 0)
        self.cl_load_btn = QPushButton("📥 重载标定（可选）")
        self.cl_load_btn.setToolTip(
            "默认已用内建标定（k 取卷筒半径和默认方向，δ=0），不需要按。\n"
            "只有换卷筒/换线径，或要用识别脚本生成的 wrist_calib.json 覆盖时才按：\n"
            "读取 run_data/scope_exports/wrist_calib.json"
        )
        self.cl_load_btn.clicked.connect(lambda: self._load_wrist_calib())
        model_row.addWidget(self.cl_load_btn)
        pos_loop_label = QLabel("角度 PID 与可选绳长前馈均以本拍实测位置为基准")
        pos_loop_label.setObjectName("muted")
        pos_loop_label.setWordWrap(True)
        pos_loop_label.setToolTip(
            "标定系数决定绳长与电机计数的换算。使用内建值前请核对实际卷筒和方向。"
        )
        model_row.addWidget(pos_loop_label, 1)
        layout.addWidget(self._cl_model_row_w)
        self.cl_calib_label = QLabel("标定：等待初始化")
        self.cl_calib_label.setObjectName("muted")
        self.cl_calib_label.setWordWrap(True)
        layout.addWidget(self.cl_calib_label)

    def _build_torque_fields(self, layout: QVBoxLayout) -> None:
        """只有直接给力矩时才显示两轴力矩输入。"""
        self._cl_force_row_w = QWidget()
        fields = _parameter_grid()
        self._cl_force_row_w.setLayout(fields)
        for i, axis in enumerate(("roll", "pitch")):
            name = axis.upper()
            field = self._cl_edit(f"界面坐标下的 {name} 期望力矩，单位 N·m", text="0.0")
            self.cl_edits[f"tau_{axis}"] = field
            _add_field(fields, i, f"τd {name}", field)
        layout.addWidget(self._cl_force_row_w)

    def _build_impedance_fields(self, layout: QVBoxLayout) -> None:
        self._cl_imp_row_w = QWidget()
        _imp_v = QVBoxLayout(self._cl_imp_row_w)
        _imp_v.setContentsMargins(0, 0, 0, 0)
        _imp_v.setSpacing(6)
        for axis in ("roll", "pitch"):
            name = axis.upper()
            self.cl_edits[f"k_{axis}"] = self._cl_edit(
                f"{name} 刚度，单位 N·m/rad。角度误差换算为弧度后乘以此值。", text="0.5"
            )
            self.cl_edits[f"d_{axis}"] = self._cl_edit(
                f"{name} 阻尼，单位 N·m/(rad/s)。使用滤波后的实测角速度，填 0 关闭阻尼。",
                text="0.0",
            )
        self.cl_edits["tau_ff_r"] = self._cl_edit(
            "重力矩幅值 Aᵣ，单位 N·m。ROLL 补偿 = −Aᵣ sin(roll)。", text="0.3"
        )
        self.cl_edits["tau_ff_p"] = self._cl_edit(
            "重力矩幅值 Aₚ，单位 N·m。PITCH 补偿 = −Aₚ sin(pitch) cos(roll)。", text="0.3"
        )
        _imp_grid = _parameter_grid()
        for _i, (_lbl, _key) in enumerate(
            (
                ("K ROLL", "k_roll"),
                ("K PITCH", "k_pitch"),
                ("D ROLL", "d_roll"),
                ("D PITCH", "d_pitch"),
                ("τff ROLL", "tau_ff_r"),
                ("τff PITCH", "tau_ff_p"),
            )
        ):
            _row, _col = divmod(_i, 3)
            _add_field_at(_imp_grid, _row, _col, _lbl, self.cl_edits[_key])
        self.cl_edits["imp_deadband"] = self._cl_edit(
            "阻抗角度死区 °（留空 = 沿用位置模式「角度参数」行的「死区」框）。\n"
            "· |e| ≤ 死区 时该项力矩置 0，抑制编码器噪声/回中抖动；\n"
            "· 填 0 = 无死区；填值 = 只用这个值，不再看位置模式那个框。",
            text="",
        )
        _add_field_at(_imp_grid, 2, 0, "死区°", self.cl_edits["imp_deadband"])
        _imp_v.addLayout(_imp_grid)
        _imp_hint = QLabel(
            "K 单位 N·m/rad，D 单位 N·m/(rad/s)，τff 为 90° 重力力矩幅值。目标角在上方设置。"
        )
        _imp_hint.setObjectName("muted")
        _imp_hint.setWordWrap(True)
        _imp_v.addWidget(_imp_hint)
        self._cl_imp_row_w.setVisible(False)
        layout.addWidget(self._cl_imp_row_w)

    def _build_tension_gains(self, layout: QVBoxLayout) -> None:
        self._cl_loop_row_w = QWidget()
        _loop_v = QVBoxLayout(self._cl_loop_row_w)
        _loop_v.setContentsMargins(0, 0, 0, 0)
        cable_note = " 可填一个共用值，或按 C1、C2、C3 顺序填三个逗号分隔的值。"
        self.cl_edits["kp_f"] = self._cl_edit(
            "张力内环比例增益，单位 counts/N。" + cable_note, text="15"
        )
        self.cl_edits["ki_f"] = self._cl_edit(
            "张力内环积分增益，单位 counts/(N·s)。步长或行程饱和时限制同向积分。" + cable_note,
            text="20",
        )
        self.cl_edits["i_term_lim"] = self._cl_edit(
            "积分项对电机目标的最大贡献，单位 counts。设为 0 关闭积分。" + cable_note, text="20"
        )
        self.cl_edits["reverse_reset_n"] = self._cl_edit(
            "误差跨过正负门槛时清除该绳积分，单位 N。设为 0 关闭。张力、张紧、力矩、阻抗共用。",
            text="0",
        )
        self.cl_edits["ff_gain"] = self._cl_edit(
            "张力模式专用。以目标张力的逐拍变化量乘此系数，单位 counts/N。设为 0 关闭。",
            text="0",
        )
        for key, label in (("kp_neg", "Kp"), ("ki_neg", "Ki")):
            self.cl_edits[key] = self._cl_edit(
                f"张力模式放绳侧 {label}。留空沿用 {label}_f。" + cable_note, text=""
            )
        l1 = _parameter_grid()
        _add_field(l1, 0, "Kp_f", self.cl_edits["kp_f"])
        _add_field(l1, 1, "Ki_f", self.cl_edits["ki_f"])
        _add_field(l1, 2, "积分上限", self.cl_edits["i_term_lim"])
        _loop_v.addLayout(l1)
        l1b = _parameter_grid()
        _add_field(l1b, 0, "换向清零N", self.cl_edits["reverse_reset_n"])
        _loop_v.addLayout(l1b)
        self._cl_loop_row_w.setVisible(False)
        layout.addWidget(self._cl_loop_row_w)

    def _build_tension_targets(self, layout: QVBoxLayout) -> None:
        # 张力模式（每缆独立张力目标；增益/积分上限已挪到上面的公共行）
        self._cl_tension_row_w = QWidget()
        _ten_v = QVBoxLayout(self._cl_tension_row_w)
        _ten_v.setContentsMargins(0, 0, 0, 0)
        _ten_v.setSpacing(6)
        self.cl_edits["sine_sign"] = self._cl_edit(
            "依次填写三绳正弦分量的符号。1,1,1 表示同相，1,-1,-1 表示后两根与第一根反相。",
            text="1,1,1",
        )
        self.cl_edits["f1_tgt"] = self._cl_edit("C1 张力目标 N", text="2.0")
        self.cl_edits["f2_tgt"] = self._cl_edit("C2 张力目标 N", text="2.0")
        self.cl_edits["f3_tgt"] = self._cl_edit("C3 张力目标 N", text="2.0")
        t1 = _parameter_grid()
        _add_field_at(t1, 0, 0, "C1目标N", self.cl_edits["f1_tgt"])
        _add_field_at(t1, 0, 1, "C2目标N", self.cl_edits["f2_tgt"])
        _add_field_at(t1, 0, 2, "C3目标N", self.cl_edits["f3_tgt"])
        self.cl_tension_sine_check = QCheckBox("正弦跟随")
        self.cl_tension_sine_check.setToolTip(
            "各绳目标 = 基值 + 符号 × 幅度 × sin(2πft + 初相)。切换或修改参数时目标可能跳变。"
        )
        self.cl_edits["sine_amp"] = self._cl_edit("张力正弦幅度，单位 N。", text="1.0")
        self.cl_edits["sine_hz"] = self._cl_edit("张力正弦频率，单位 Hz。", text="0.5")
        self.cl_edits["sine_phase"] = self._cl_edit(
            "相位 φ [deg]：三缆共用的初相。0 = 从 0 开始涨。", text="0"
        )
        _add_field_at(t1, 1, 0, "幅度N", self.cl_edits["sine_amp"])
        _add_field_at(t1, 1, 1, "频率Hz", self.cl_edits["sine_hz"])
        _add_field_at(t1, 1, 2, "相位°", self.cl_edits["sine_phase"])
        _ten_v.addLayout(t1)
        self.cl_tension_sine_check.toggled.connect(self._on_tension_sine_toggled)
        t2 = _parameter_grid()
        _add_field_at(t2, 0, 0, "Kp放绳", self.cl_edits["kp_neg"])
        _add_field_at(t2, 0, 1, "Ki放绳", self.cl_edits["ki_neg"])
        _add_field_at(t2, 0, 2, "速度前馈", self.cl_edits["ff_gain"])
        t2.addWidget(self.cl_tension_sine_check, 1, 0, 1, 2)
        _add_field_at(t2, 1, 1, "符号", self.cl_edits["sine_sign"])
        self.cl_auto_tune_check = QCheckBox("自动调参")
        self.cl_auto_tune_check.setToolTip(
            wrist_autotune.summary_text() + " 与正弦跟随互斥，数据写入 run_data/sine/。"
        )
        self.cl_auto_tune_check.toggled.connect(self._on_auto_tune_toggled)
        self.cl_auto_tune_check.setVisible(False)  # 逻辑保留，界面隐藏
        self.cl_autotune_btn = QPushButton("🤖 自动调参…")
        self.cl_autotune_btn.setToolTip(
            "打开独立的「自动调参」小窗口：\n"
            "· 可手填 张力环 Kp/Ki/积分上限/每拍限幅、阻抗环 K/D/τmax/死区\n"
            "· 也可让程序按指标自动改参（每轮结束自动写回）\n"
            "· 两个环各自独立：张力环跑正弦+阶跃，阻抗环跑角度阶跃"
        )
        self.cl_autotune_btn.clicked.connect(self._open_autotune_window)
        self.cl_edits["auto_rounds"] = self._cl_edit(
            "张力自动调参轮数。可在独立调参窗口设置，停止闭环会中止测试。", text="3"
        )
        _ten_v.addLayout(t2)
        self._cl_tension_row_w.setVisible(False)
        layout.addWidget(self._cl_tension_row_w)

    def _build_hybrid_fields(self, layout: QVBoxLayout) -> None:
        self._cl_c1_position_row_w = QWidget()
        hybrid_layout = QVBoxLayout(self._cl_c1_position_row_w)
        hybrid_layout.setContentsMargins(0, 0, 0, 0)
        hybrid_layout.setSpacing(8)
        self._c1_position_edits = {}
        self._hybrid_tension_labels = {}

        return_group = QGroupBox("复位绳张力控制")
        angle_group = QGroupBox("角度绳位置控制")
        sine_group = QGroupBox("混合正弦设置")
        return_grid = QGridLayout(return_group)
        angle_grid = QGridLayout(angle_group)
        sine_grid = QGridLayout(sine_group)
        for group, grid in (
            (return_group, return_grid),
            (angle_group, angle_grid),
            (sine_group, sine_grid),
        ):
            grid.setContentsMargins(10, 10, 10, 10)
            grid.setHorizontalSpacing(10)
            grid.setVerticalSpacing(6)
            for column in range(3):
                grid.setColumnMinimumWidth(2 * column, 76)
                grid.setColumnMinimumWidth(2 * column + 1, 96)
            grid.setColumnStretch(6, 1)
            hybrid_layout.addWidget(group)

        def _add_hybrid_fields(grid, fields, offset=0):
            for i, (key, label, default, tooltip) in enumerate(fields, offset):
                row, column = divmod(i, 3)
                lb = QLabel(label)
                lb.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
                grid.addWidget(lb, row, 2 * column)
                edit = self._cl_edit(tooltip, text=default)
                self._c1_position_edits[key] = edit
                grid.addWidget(edit, row, 2 * column + 1)
                if key.startswith("c1_pos_"):
                    self._hybrid_tension_labels[key] = (lb, label)
            return (offset + len(fields) + 2) // 3

        self.cl_return_cable_combo = QComboBox()
        for i, motor in enumerate(MOTOR_FOR_CABLE, 1):
            self.cl_return_cable_combo.addItem(f"C{i} / M{motor}")
        self.cl_return_cable_combo.setToolTip(
            "停环后选择复位绳。张力反馈取观测台映射到该绳的实测通道。"
        )
        self.cl_return_cable_combo.currentIndexChanged.connect(self._on_hybrid_return_changed)
        return_grid.addWidget(QLabel("复位绳"), 0, 0, Qt.AlignRight)
        return_grid.addWidget(self.cl_return_cable_combo, 0, 1)
        _add_hybrid_fields(
            return_grid,
            (
                ("c1_pos_target", "C1 目标 N", "5", "复位绳张力目标，单位 N。"),
                (
                    "c1_pos_max_n",
                    "直停上限 N",
                    "25",
                    "混合模式三缆共用，取本值与主窗通用直停值中较小者。超过即 STOP 断力矩。",
                ),
                ("c1_pos_kp", "C1 Kp", "5", "复位绳张力比例增益，单位 counts/N。"),
                ("c1_pos_ki", "C1 Ki", "0", "复位绳张力积分增益，单位 counts/(N·s)。"),
                ("c1_pos_kd", "C1 Kd", "0", "复位绳张力反馈微分增益，单位 counts·s/N。"),
                ("c1_pos_ff", "C1 前馈", "0", "按实测姿态补偿复位绳的绳路变化，系数 0~1。"),
                ("c1_pos_step", "C1 步长", "5", "复位绳距实测位置的单拍增量上限，单位 counts。"),
                (
                    "c1_pos_travel",
                    "C1 行程 ±c",
                    "3000",
                    "复位绳相对启动实测位置的行程，单位 counts。",
                ),
                ("c1_pos_i_limit", "C1 积分上限", "5", "复位绳积分项最大贡献，单位 counts。"),
                ("c1_pos_min_n", "C1 下限 N", "0.2", "用于校验复位绳张力目标。"),
                (
                    "c1_pos_work_n",
                    "张力上限 N",
                    "",
                    "三缆工作上限，留空按有效直停值自动预留超调余量。",
                ),
            ),
            offset=1,
        )
        self.cl_solve_check = QCheckBox("解算限幅")
        self.cl_solve_check.setChecked(True)
        self.cl_solve_check.setToolTip(
            "用 R 静力解出另外两根绳的张力，并把复位绳目标钳进\n"
            "「两根绳都落在 [下限, 上限]」的可行区间（复用上方 N 上下限）。\n"
            "关掉则行为与旧版一致（只显示解算，不参与控制）。"
        )
        self.cl_solve_check.toggled.connect(self._save_layout)
        return_grid.addWidget(self.cl_solve_check, 4, 4, 1, 2)
        self._hybrid_limit_note = QLabel()
        return_grid.addWidget(self._hybrid_limit_note, 4, 0, 1, 4)
        defaults = self._hybrid_tension_fields()
        self._hybrid_tension_profiles = [dict(defaults) for _ in MOTOR_FOR_CABLE]

        ff_row = _add_hybrid_fields(
            angle_grid,
            (
                ("roll_tgt", "Roll 目标 °", "", "留空启动时用该轴实测角度。"),
                ("pitch_tgt", "Pitch 目标 °", "", "留空启动时用该轴实测角度。"),
                ("pos_limit", "目标限幅 °", "25", "混合模式两轴目标角限幅。"),
                ("pos_kp", "默认角 Kp", "0.2", "下方留空的逐绳角度 Kp 使用该值。"),
                ("pos_ki", "默认角 Ki", "0", "下方留空的逐绳角度 Ki 使用该值，单位 1/s。"),
                ("pos_kd", "角度 Kd", "0", "角度微分增益，单位 s。"),
                ("pos_step", "角度绳步长", "5", "角度绳距实测位置的单拍增量上限，单位 counts。"),
                ("pos_deadband", "角度死区 °", "0.3", "混合模式角度误差死区。"),
            ),
        )
        self._hybrid_ff_checks = (QCheckBox("Roll 前馈"), QCheckBox("Pitch 前馈"))
        for axis, (check, key) in enumerate(
            zip(self._hybrid_ff_checks, ("pos_ff", "pos_ff_pitch"))
        ):
            check.setChecked(True)
            check.setToolTip("只切换该轴的绳长前馈，角度 PI 继续工作。")
            check.toggled.connect(self._save_layout)
            angle_grid.addWidget(check, ff_row, axis * 2, Qt.AlignRight)
            coefficient = self._cl_edit("该轴的绳长前馈系数 0~1。填 0 时该轴无前馈补偿。")
            coefficient.editingFinished.connect(self._save_layout)
            self._c1_position_edits[key] = coefficient
            angle_grid.addWidget(coefficient, ff_row, axis * 2 + 1)

        pi_grid = QGridLayout()
        for column, title in enumerate(
            ("逐绳角度 PI", "Roll Kp", "Roll Ki", "Pitch Kp", "Pitch Ki")
        ):
            pi_grid.addWidget(QLabel(title), 0, column)
        self._hybrid_pi_edits = []
        self._hybrid_pi_labels = []
        for i, motor in enumerate(MOTOR_FOR_CABLE):
            name = QLabel(f"C{i + 1} / M{motor}")
            self._hybrid_pi_labels.append(name)
            pi_grid.addWidget(name, i + 1, 0)
            row = []
            for column in range(1, 5):
                edit = self._cl_edit("此绳在该轴上的角度增益。留空使用上方对应默认增益。", text="")
                edit.setPlaceholderText("默认")
                edit.editingFinished.connect(self._save_layout)
                pi_grid.addWidget(edit, i + 1, column)
                row.append(edit)
            self._hybrid_pi_edits.append(row)
        angle_grid.addLayout(pi_grid, ff_row + 1, 0, 1, 6)
        self._show_hybrid_return_selection()

        self.cl_c1_sine_check = QCheckBox("混合正弦")
        self.cl_c1_sine_check.setToolTip(
            "复位绳张力和关节角度使用下方的正弦参数。幅值为 0 时保持该目标。\n"
            "两路共用一个时间零点，数据保存到 run_data/sine/。"
        )
        self.cl_c1_sine_check.toggled.connect(
            lambda on: self._on_c1_test_toggled(on, self.cl_c1_auto_check)
        )
        sine_grid.addWidget(self.cl_c1_sine_check, 0, 0, 1, 4, Qt.AlignLeft)
        _add_hybrid_fields(
            sine_grid,
            (
                ("c1_sine_sign", "张力符号", "1", "复位绳张力正弦符号，+1 或 −1。"),
                ("c1_sine_amp", "张力幅度 N", "3", "复位绳张力正弦幅度，填 0 保持恒张力。"),
                ("c1_sine_hz", "张力频率 Hz", "0.25", "复位绳张力正弦频率。"),
                ("c1_sine_phase", "张力相位 °", "0", "复位绳张力正弦相位，−360~360°。"),
                ("ang_sine_roll", "Roll 幅值 °", "0", "Roll 正弦幅值，填 0 保持 Roll 目标。"),
                ("ang_sine_pitch", "Pitch 幅值 °", "0", "Pitch 正弦幅值，填 0 保持 Pitch 目标。"),
                ("ang_sine_hz", "角度频率 Hz", "0.2", "Roll 与 Pitch 共用的角度正弦频率。"),
            ),
            offset=2,
        )
        self.cl_c1_auto_check = QCheckBox("混合自动调参")
        self.cl_c1_auto_check.setToolTip(
            "一次起环跑完整序列，并把每档数据落盘。\n"
            + hybrid_autotune.summary_text().replace("C1", "复位绳")
            + "\n自动调参更新所选绳的张力参数和默认角度 Kp/Ki。逐绳填写的增益由你调节。"
        )
        self.cl_c1_auto_check.toggled.connect(
            lambda on: self._on_c1_test_toggled(on, self.cl_c1_sine_check)
        )
        hybrid_test_row = QHBoxLayout()
        auto_rounds = self._cl_edit("混合自动调参轮数，1~6。", text="3")
        self._c1_position_edits["c1_auto_rounds"] = auto_rounds
        for widget in (self.cl_c1_auto_check, QLabel("调参轮数"), auto_rounds):
            hybrid_test_row.addWidget(widget)
        hybrid_test_row.addStretch(1)
        hybrid_layout.addLayout(hybrid_test_row)
        self._cl_c1_position_row_w.setVisible(False)
        layout.addWidget(self._cl_c1_position_row_w)

    def _build_preload_fields(self, layout: QVBoxLayout) -> None:
        """三种模式共用同一预紧输入，避免在隐藏的力矩页修改张紧目标。"""
        self._cl_preload_row_w = QWidget()
        row = QHBoxLayout(self._cl_preload_row_w)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(_FIELD_GAP)
        self._preload_label = QLabel()
        self._preload_label.setMinimumWidth(_LABEL_WIDTH)
        self._preload_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(self._preload_label)
        self.cl_edits["preload"] = self._cl_edit(
            "三种模式共享预紧量 t，单位 N。张紧模式指定目标，力矩和阻抗模式指定下限。",
            text="1.0",
        )
        row.addWidget(self.cl_edits["preload"])
        self._cl_tight_row_w = QLabel("三绳目标 = t × 当前姿态的单位零空间向量")
        self._cl_tight_row_w.setObjectName("muted")
        self._cl_tight_row_w.setWordWrap(True)
        row.addWidget(self._cl_tight_row_w, 1)
        self._cl_alloc_row_w = QWidget()
        fields = QHBoxLayout(self._cl_alloc_row_w)
        fields.setContentsMargins(0, 0, 0, 0)
        fields.setSpacing(_FIELD_GAP)
        self.cl_edits["alpha_cap"] = self._cl_edit(
            "期望力矩的实现比例上限。实际 α 还受三绳张力范围和预紧下限约束。", text="1.0"
        )
        self.cl_edits["tau_ki"] = self._cl_edit(
            f"力矩误差慢积分增益，单位 1/s。填 0 关闭，修正量限幅 ±{TAU_TRIM_MAX:g} N·m。",
            text="0",
        )
        for label, key in (("α上限", "alpha_cap"), ("τ修正", "tau_ki")):
            caption = QLabel(label)
            caption.setMinimumWidth(_LABEL_WIDTH)
            caption.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            fields.addWidget(caption)
            fields.addWidget(self.cl_edits[key])
        fields.addStretch(1)
        row.addWidget(self._cl_alloc_row_w, 1)
        layout.addWidget(self._cl_preload_row_w)

    def _build_travel_limits(self, layout: QVBoxLayout) -> None:
        # 四种张力内环共用方向与行程，只有力矩和阻抗使用绳长补偿。
        self._cl_force_common_row_w = QWidget()
        _fc_v = QVBoxLayout(self._cl_force_common_row_w)
        _fc_v.setContentsMargins(0, 0, 0, 0)
        self.cl_edits["trim_sign"] = self._cl_edit(
            "收绳方向 = −sign(k)。+1 表示计数增大时收绳，−1 表示计数减小时收绳。"
            "更换电机或接线后须核对标定系数的符号。",
            text="—",
        )
        self.cl_edits["trim_sign"].setReadOnly(True)
        self.cl_edits["max_trim"] = self._cl_edit("位置微调限幅 counts", text="3000")
        self.cl_edits["ff_len"] = self._cl_edit(
            "实测绳长前馈系数 0~1。仅根据实测姿态变化补偿绳长。\n"
            "每拍前馈 = 本值 × k_i × [L_i(θ_now) − L_i(θ_ref)]\n"
            "θ_ref 为上次已发送指令对应的位姿。姿态不变时补偿归零。\n"
            "0 关闭（默认），1 按模型补偿全部变化。仅用于力矩和阻抗模式。\n"
            "增量模式只受行程限制。勾选协调前馈后，改用响应模型，合成量受速度、步长及行程限制。",
            text="0",
        )
        _fc = _parameter_grid()
        _add_field(_fc, 0, "trim方向", self.cl_edits["trim_sign"])
        _add_field(_fc, 1, "trim限幅", self.cl_edits["max_trim"])
        self._length_ff_label = QLabel("绳长前馈")
        self._length_ff_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        _fc.addWidget(self._length_ff_label, 0, 4)
        _fc.addWidget(self.cl_edits["ff_len"], 0, 5)
        _fc_v.addLayout(_fc)
        self._cl_force_common_row_w.setVisible(False)
        layout.addWidget(self._cl_force_common_row_w)

    def _build_lead_fields(self, layout: QVBoxLayout) -> None:
        self._lead_row = QWidget()
        lead_layout = QVBoxLayout(self._lead_row)
        lead_layout.setContentsMargins(0, 0, 0, 0)
        self.cl_lead_check = QCheckBox("三绳协调前馈（实验，位置指令，替代增量算法）")
        self.cl_lead_check.setToolTip(
            "仅力矩与阻抗。尚未通过全工况验证。绳长前馈系数为 0 时完全关闭。需标定响应增益和带载速度，"
            "三路共用。PI 优先，余量不足时同比缩小三路几何前馈。"
        )
        lead_layout.addWidget(self.cl_lead_check)
        self._lead_fields = QWidget()
        lead_grid = _parameter_grid()
        self._lead_fields.setLayout(lead_grid)
        for idx, (key, label, tip, default) in enumerate(
            (
                ("ff_response", "响应 1/s", "位置领先量到速度的一阶增益，需实测。", ""),
                ("ff_speed", "速度 c/s", "三路带载可用速度的保守值，不能超过固件上限。", ""),
                ("ff_reserve", "PI 预留 %", "留给 PI 的位置领先量百分比 [0,100)。", "20"),
            )
        ):
            self.cl_edits[key] = self._cl_edit(tip, text=default)
            _add_field(lead_grid, idx, label, self.cl_edits[key])
        lead_layout.addWidget(self._lead_fields)
        self._lead_fields.hide()
        self.cl_lead_check.toggled.connect(self._lead_fields.setVisible)
        self._lock_lead_settings(False)
        layout.addWidget(self._lead_row)

    def _build_tension_limits(self, layout: QVBoxLayout) -> None:
        # fmax_f 沿用旧布局的保护值；工作上限独立设置。
        self._cl_flim_row_w = QWidget()
        _fl_v = QHBoxLayout(self._cl_flim_row_w)
        _fl_v.setContentsMargins(0, 0, 0, 0)
        self._fl_v = _fl_v
        self.cl_edits["f_min"] = self._cl_edit(
            "逐缆张力下限 N（TDA 分配下界；松绳告警仍由观测台守卫负责）", text="0.5"
        )
        self.cl_edits["f_work"] = self._cl_edit(
            "各缆的目标上限。留空自动预留 min(1 N, 直停值的 10%)。达到时禁止该缆继续收绳。", text=""
        )
        self.cl_edits["fmax_f"] = self._cl_edit(
            "任一缆实测张力超过此值即请求 STOP 断力矩，腕部可能下垂。保护后须手动重新使能。",
            text="30",
        )
        _fl = _parameter_grid()
        _add_field(_fl, 0, "张力下限 N", self.cl_edits["f_min"])
        _add_field(_fl, 1, "张力上限 N", self.cl_edits["f_work"])
        _add_field(_fl, 2, "直停上限 N", self.cl_edits["fmax_f"])
        self._limit_edits = [self.cl_edits[k] for k in ("f_min", "f_work", "fmax_f")]
        self._limit_edits += [
            self._c1_position_edits[k] for k in ("c1_pos_min_n", "c1_pos_work_n", "c1_pos_max_n")
        ]
        for edit in self._limit_edits:
            edit.textChanged.connect(self._publish_limits)
        _fl_v.addLayout(_fl)
        self._cl_flim_row_w.setVisible(False)
        layout.addWidget(self._cl_flim_row_w)

        self._cl_bound_row_w = QWidget()
        _bd_v = QVBoxLayout(self._cl_bound_row_w)
        _bd_v.setContentsMargins(0, 0, 0, 0)
        _bd_v.setSpacing(6)
        self.cl_edits["t_min"] = self._cl_edit(
            "张紧 t 下限 N，低于则⚠预紧丢失（留空=不启用）", text=""
        )
        self.cl_edits["t_max"] = self._cl_edit(
            "张紧 t 上限 N：超出⚠预紧超限，且张紧目标被钳到此值（留空=不启用）", text=""
        )
        for key, axis in (("tau_r_max", "ROLL"), ("tau_p_max", "PITCH")):
            self.cl_edits[key] = self._cl_edit(
                f"{axis} 目标力矩的绝对值上限，单位 N·m。留空关闭。单轴裁剪可能改变合力矩方向。",
                text="",
            )
        b1 = _parameter_grid()
        _add_field(b1, 0, "tmin", self.cl_edits["t_min"])
        _add_field(b1, 1, "tmax", self.cl_edits["t_max"])
        _bd_v.addLayout(b1)
        b2 = _parameter_grid()
        _add_field(b2, 0, "τr上限", self.cl_edits["tau_r_max"])
        _add_field(b2, 1, "τp上限", self.cl_edits["tau_p_max"])
        self._torque_bounds = QWidget()
        self._torque_bounds.setLayout(b2)
        _bd_v.addWidget(self._torque_bounds)
        self._cl_bound_row_w.setVisible(False)
        layout.addWidget(self._cl_bound_row_w)

    def _build_recording_and_status(self, layout: QVBoxLayout) -> None:
        # 张力串口/守卫 UI 在张力·R 观测台（RTensionWindow）内。
        self.cl_record_check = QCheckBox("⏺ 记录标定数据")
        self.cl_record_check.setToolTip(
            "闭环运行时按 100Hz 记录 t/角度/M27-29 ABS/张力 + R/τ/trim/ω/flags 到 CSV；\n"
            "取消勾选或停止闭环时落盘（run_data/scope_exports/），\n"
            "随后离线识别：python -m tools.identify_wrist_calib <csv>"
        )
        self.cl_record_check.toggled.connect(self._on_record_toggled)
        layout.addWidget(self.cl_record_check)

        self.cl_btn = QPushButton("▶ 启动闭环")
        self.cl_btn.setToolTip(
            "仅闭环成功启动后持续记录，停环自动保存到 run_data/experiments/。\n"
            "包含控制、舵机、磁编、张力、参数和事件，无需勾选记录标定数据。"
            if settings.EXPERIMENT_LOG_ON
            else "本次进程已通过 MMHAND_EXPERIMENT_LOG=0 关闭实验自动记录。"
        )
        self.cl_btn.setStyleSheet("font-weight: bold; padding: 8px;")
        self.cl_btn.clicked.connect(self._toggle_closed_loop)
        _run_row = QHBoxLayout()
        _run_row.setContentsMargins(0, 0, 0, 0)
        _run_row.setSpacing(8)
        _run_row.addWidget(self.cl_btn, 1)
        _run_row.addWidget(self.cl_autotune_btn)
        layout.addLayout(_run_row)
        self.cl_status = QLabel("未启动。请核对零位、方向、目标和张力阈值。")
        self.cl_status.setObjectName("muted")
        self.cl_status.setWordWrap(True)
        layout.addWidget(self.cl_status)
        self.cl_tension_warning = QLabel("⚠ 位置模式缺少完整张力反馈，无法保证三缆过载保护")
        self.cl_tension_warning.setStyleSheet("color: #f59e0b; font-weight: bold;")
        self.cl_tension_warning.hide()
        layout.addWidget(self.cl_tension_warning)

    def _on_cl_mode_changed(self, index: int) -> None:
        mode = self.cl_mode_combo.itemData(index) or "position"
        if mode == self._cl_mode:
            return
        if self.cl_enabled:
            self._stop_closed_loop("切换控制模式", popup=False)  # 运行中切模式 → 先停
        self._cl_mode = mode
        self._apply_cl_mode_visibility()
        self._save_layout()

    HYBRID_CURVE_KEYS = ("pose_roll", "pose_roll_tgt", "pose_pitch", "pose_pitch_tgt")

    def _ensure_hybrid_curves(self) -> None:
        """进入混合模式时补上两轴的目标与反馈曲线，保留已勾选项。"""
        channels = getattr(self, "channels", None)
        if not channels:
            return
        added = []
        for key in self.HYBRID_CURVE_KEYS:
            ch = channels.get(key)
            item = getattr(ch, "tree_item", None) if ch is not None else None
            if item is None:
                continue
            if item.checkState(0) != Qt.Checked:
                # 置勾会触发 itemChanged → `_on_tree_changed` 自动建曲线
                item.setCheckState(0, Qt.Checked)
                added.append(ch.name)
        if added:
            try:
                self._ctrl_status(
                    "📈 混合模式：已自动勾选位姿曲线 —— "
                    + "、".join(added)
                    + "（不需要可在通道树里取消）",
                    log=True,
                )
            except AttributeError:
                pass

    def _axis_selection_changed(self, _checked):
        if getattr(self, "cl_enabled", False):
            self._refresh_cl_param_cache()

    def _apply_cl_mode_visibility(self) -> None:
        """按当前模式切换参数区。共用的阈值与保护设置保持可见。"""
        self._publish_limits()
        force = self._cl_mode in FORCE_MODES
        c1_position = self._cl_mode == "c1_position"
        # 目标角行：张力/张紧/力矩不需要（目标就是 f_d / t / τ），阻抗需要。
        wants_tgt = self._cl_mode not in ("force", "tension", "tight")
        if getattr(self, "_cl_tgt_row_w", None) is None:
            return
        self._cl_tgt_row_w.setVisible(wants_tgt and not c1_position)
        self._cl_par_row_w.setVisible(not force and not c1_position)
        self._cl_step_row_w.setVisible(not c1_position)
        self._cl_model_row_w.setVisible(not force)
        self.cl_calib_label.setVisible(not force)
        self._cl_force_row_w.setVisible(self._cl_mode == "force")
        loop_row = getattr(self, "_cl_loop_row_w", None)
        if loop_row is not None:
            loop_row.setVisible(force)
        imp_row = getattr(self, "_cl_imp_row_w", None)
        if imp_row is not None:
            imp_row.setVisible(self._cl_mode == "impedance")
        self._cl_tension_row_w.setVisible(self._cl_mode == "tension")
        self._cl_c1_position_row_w.setVisible(c1_position)
        show_axes = self._cl_mode in ("position", "force", "impedance")
        self.cl_roll_check.setVisible(show_axes)
        self.cl_pitch_check.setVisible(show_axes)
        tight = self._cl_mode == "tight"
        torque = self._cl_mode in TORQUE_MODES
        self._cl_preload_row_w.setVisible(tight or torque)
        self._preload_label.setText("目标 t N" if tight else "预紧下限 N")
        self._cl_tight_row_w.setVisible(tight)
        self._cl_alloc_row_w.setVisible(torque)
        self._torque_bounds.setVisible(torque)
        self._length_ff_label.setVisible(torque)
        self.cl_edits["ff_len"].setVisible(torque)
        self._cl_force_common_row_w.setVisible(force)
        self._lock_lead_settings(self.cl_enabled)
        self._cl_bound_row_w.setVisible(force)
        flim_row = getattr(self, "_cl_flim_row_w", None)
        if flim_row is not None:
            flim_row.setVisible(not c1_position)
        sweep_ok = self._cl_mode in ("position", "impedance")
        if not sweep_ok:
            self.sweep_check.setChecked(False)
        self.sweep_check.setEnabled(sweep_ok)
        if c1_position:
            try:
                self._ensure_hybrid_curves()
            except (AttributeError, RuntimeError):
                pass
        try:
            self._sync_sweep_widgets()
        except (AttributeError, RuntimeError):
            pass

    POS_LOOP_NAME = "PID+前馈"

    def _pos_loop_name(self) -> str:
        """状态行/日志里的位置环结构名（唯一结构，保留方法供调用点不变）。"""
        return self.POS_LOOP_NAME

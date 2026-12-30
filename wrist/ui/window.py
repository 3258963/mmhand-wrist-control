"""腕部主窗口。各功能类共享此窗口的状态，由这里统一初始化。"""

from __future__ import annotations

import queue
import threading
import time
from collections import deque

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QApplication, QMainWindow

import wrist.recording.safety as safety
from wrist.control.feedforward import LengthRate
from wrist.control.impedance import RateFilter
from wrist.feedback.filter import WristAxisFilter
from wrist.feedback.snapshot import POSE_MAX_S, GenerationGuard
from wrist.runtime.calibration import CalibrationMixin
from wrist.runtime.capture import CaptureMixin
from wrist.runtime.connection import ConnectionMixin
from wrist.runtime.direct import DirectMixin
from wrist.runtime.hybrid import HybridMixin
from wrist.runtime.impedance import ImpedanceMixin
from wrist.runtime.lifecycle import LifecycleMixin
from wrist.runtime.loop import LoopMixin
from wrist.runtime.output import OutputMixin
from wrist.runtime.parameters import ParametersMixin
from wrist.runtime.protection import ProtectionMixin
from wrist.runtime.sensor import SensorMixin
from wrist.runtime.sequences import SequencesMixin
from wrist.runtime.tension import TensionMixin
from wrist.runtime.torque import TorqueMixin
from wrist.settings import DIRECT_SIGN, SERVO_TARGETS, TENSION_CH_FOR_CABLE, TENSION_POLL_HZ
from wrist.ui.control_panel import ControlPanelMixin
from wrist.ui.curves import CurvesMixin
from wrist.ui.direct_panel import DirectPanelMixin
from wrist.ui.display import DisplayMixin
from wrist.ui.layout import LayoutMixin
from wrist.ui.platform import harden_process_timing, install_no_wheel_guard
from wrist.ui.shell import ShellMixin


class ScopeWindow(
    ShellMixin,
    DirectPanelMixin,
    ControlPanelMixin,
    CurvesMixin,
    DisplayMixin,
    LayoutMixin,
    ConnectionMixin,
    DirectMixin,
    ProtectionMixin,
    SensorMixin,
    CalibrationMixin,
    LifecycleMixin,
    ParametersMixin,
    ImpedanceMixin,
    TorqueMixin,
    OutputMixin,
    CaptureMixin,
    TensionMixin,
    SequencesMixin,
    HybridMixin,
    LoopMixin,
    QMainWindow,
):
    exportFinished = Signal()

    _H_MARKER_MAX = 20

    def __init__(self, default_port: str = ""):
        super().__init__()
        # 创建面板时就会读取模式与保护阈值，需要先区分界面线程与工作线程。
        self._gui_thread_id = threading.get_ident()
        self._ui_queue = deque()
        self._feedback_lock = threading.Lock()
        self._tick = threading.local()
        self._experiment = None
        self._experiment_writers = []
        self._ff_len_ref = None
        self._geo_rate = LengthRate()
        self._diag_rate = RateFilter(tau_s=0.03, dt_max=POSE_MAX_S)
        self._lease_blocked = False
        self._stop_lock = threading.RLock()
        self._protect_trip = None
        self._pending_hold = None
        self._stop_pending = False
        self._estop_at = 0.0
        self._stop_ack = None
        self._published_limits = None
        self._enabling = False
        self._cl_active_mask = None
        self._last_tick_at = 0.0
        self._tau_trim = [0.0, 0.0]
        self._last_ticket = None
        self._entry_ticket = None
        self._generation_guard = GenerationGuard()
        self._gain_pending = False
        install_no_wheel_guard()  # 滚轮不得改控制模式/步长/波特率等（全局一次）
        harden_process_timing()  # 时钟精度 1ms + 关闭 EcoQoS，最小化不掉频
        self.setWindowTitle("MMHand 三绳腕部控制 · J16/J17 · M27–M29")
        screen = QApplication.primaryScreen().availableGeometry()
        w = min(1600, max(1100, screen.width() - 80))
        h = min(900, max(620, screen.height() - 80))
        self.resize(w, h)
        self.move(
            max(0, screen.x() + (screen.width() - w) // 2),
            max(0, screen.y() + (screen.height() - h) // 2),
        )
        self.channels = {}
        self.rx_queue = queue.Queue()
        self.rx_thread = None
        self._link_rates = {}
        self._plot_changes = 0
        self._plot_change_s = None
        self.connected = False
        self.plot_frozen = False
        self._paused_data = {}
        self._curve_cache = {}
        self._tension_plot_dirty = False
        self._plot_end = None
        self._paused_dirty = False
        self._hover_series = {}
        self.t0 = self._session_wall_t0 = None
        self.status_info = {
            "state": None,
            "servo_online": 0,
            "encoder_online": 0,
            "can_online": 0,
            "multiturn_unknown": 0,
            "direct_reject": 0,
            "control_mode": 0,
            "control_enabled": 0,
        }
        self.route_info = {"scan_state": 0, "controllable_bitmap": 0, "valid_bitmap": 0}
        self.last_servo_abs_all = None
        self._direct_sign = dict(DIRECT_SIGN)
        self._hybrid_solve_limited = False
        self.direct_sign_combo = None
        self._overload_motors = {}
        self._status_rx_at = 0.0
        self._admit_sent_at = 0.0
        self._prior_applied_generation = None
        self.armed = False
        self.targets = {m: None for m in SERVO_TARGETS}
        self._zero_poll_count = 0
        self._ramp_state = {}
        self._ramp_first_tick = False
        self._visible_series = {}
        # 曲线点数密度（点/像素）：_adapt_density 按 paint 实测在 0.25~3 之间自动调，
        # 帧率钉在 PLOT_HZ，点数让路（不会出现"为了画全点把帧率拖到 30"）。
        self._pts_per_px = 2.0
        # 运行遥测计数（仅 MMHAND_TELEMETRY 生效时被写入/读取）
        self._table_frames = 0
        self._tele_gap_ms = 0.0
        self._tele_last = None
        self._tele_max: dict[str, float] = {}
        self._release_plan = None  # 一键松绳分步执行态
        self._reject_dlg = None  # 门禁拒绝弹窗（懒建，_reject 里创建）
        self._tighten_cl_active = False  # 当前闭环是否由一键紧绳启动（停环弹窗用）
        self._latest_t = None
        self._motor_origin = {m: None for m in SERVO_TARGETS}
        self.target_edits = {}
        self.cable_enable_checks = {}  # motor -> QCheckBox（_build_control_panel 填）
        self.jog_buttons_by_motor = {}  # motor -> [minus, plus]
        self.go_buttons = {}  # motor -> Go 按钮
        self._cl_motor_on = frozenset(SERVO_TARGETS)  # 本轮闭环实际驱动的电机（启动时快照）
        self.cl_enabled = False
        self._want_closed_loop = False
        self._want_goto_zero = False
        self.cl_edits = {}
        self.watch_window = None
        self.rt_window = None
        self.wrist_calib = None
        self._tension_sensor = None  # transmitter.ZnsvTransmitter（连接后非 None，观测台直接持有）
        self._tension_port_name = ""
        self._tension_ch_map = list(TENSION_CH_FOR_CABLE)  # C1/C2/C3 ← CHn（观测台可改）
        self._tension_thread = None
        self._tension_last = None  # (time.perf_counter(), [f1,f2,f3]) 绝对张力（守卫用）
        self._tension_zero = None  # 本地零位 [z1,z2,z3]N | None（仅观测台显示用）
        self._tension_hist = [deque(maxlen=7500) for _ in range(3)]  # 全量历史：7500 帧@250Hz=30s
        self._tension_hist_disp = [deque(maxlen=240) for _ in range(3)]
        self._tension_feed_count = 0
        self._tension_raws_last = None  # 最近一帧 8 通道 raw（观测台 CH 条）
        # 张力 UI 控件在张力·R 观测台打开时才创建；此前置空防 AttributeError。
        self.tension_btn = None
        self.tension_status = None
        self.tension_fmin_edit = None
        self.tension_fmax_edit = None
        self._tension_guard_saved = {"f_min": "", "f_max": ""}
        # 串口号/波特率同款持久镜像（换 USB 口后不必每次重选）。
        self._tension_link_saved = {"port": "", "baud": "", "hz": f"{TENSION_POLL_HZ:g}"}
        self._tension_estimate_k = ["", ""]  # C2/C3 标定刚度，N/mm
        self._tension_trend_on = True
        # 观测台绳长卡折叠态（方案二改：R/绳长与张力同屏，绳长默认展开可折）。
        self._tension_len_folded = False
        self._calib_rec = None  # 标定记录态 {t0, t[], cols[][]} | None
        self._force_recovery = False  # 一键紧绳恢复态（徽章"恢复中"；停环清）
        self._recovery_ok_since = None  # 全缆进界连续起始时刻（300ms 自动清标志）
        self.estop_latched = False
        self._admit_poll = 0
        self.angle_baseline = {16: None, 17: None}
        self._angle_baseline_raw = {16: None, 17: None}
        self._enc_filt_raw = {16: None, 17: None}
        self._axis_filter = {16: WristAxisFilter(), 17: WristAxisFilter()}
        self._pending_target = None
        self.rate_counters = {
            k: deque() for k in ("enc_raw", "enc_mapped", "servo_abs", "servo_raw", "servo_telem")
        }

        self._build_channels()
        self._build_ui(default_port)
        self._build_timers()
        self.exportFinished.connect(self._export_done)
        # 先恢复布局，再用标定 k 的符号确定各绳收紧方向。
        self._load_layout()
        self._publish_limits()
        self._load_wrist_calib(quiet=True)

    def closeEvent(self, event):
        if self.watch_window is not None:
            self.watch_window.close()  # Qt.Window 子窗不随父窗级联关闭，需显式关
        if self.rt_window is not None:
            self.rt_window.close()
        # 正弦记录：无论有没有在跑闭环，关窗都要收口（未武装时 _on_stop 不会执行）
        self._sine_log_close()
        t = getattr(self, "_direct_log_timer", None)
        if t is not None:
            t.stop()
        self._direct_log_close()
        self._safety("APP_CLOSE")
        if self._tension_sensor is not None:
            self._tension_disconnect("主窗关闭")
        self._save_layout()
        if self.armed:
            self._on_stop()
        self._disconnect()
        try:
            # 正常退出才写 session 日志；safety 日志是逐行 flush 的，崩溃也不丢
            from wrist.recording.session_log import close_session_log

            close_session_log()
        except Exception:
            pass
        if self._tension_thread is not None:
            self._close_after_tension = True
            event.ignore()
            return
        # 电机停止及串口断开完成后才等最后的落盘，绝不把等待放进停环或急停路径。
        deadline = time.monotonic() + 2.0
        for thread in self._experiment_writers:
            thread.join(max(0.0, deadline - time.monotonic()))
            if thread.is_alive():
                safety.safety_log("RECORD_WARNING", message="退出时自动记录未写完")
        super().closeEvent(event)

"""位置环（绳长前馈×k_ff + PI，每拍步长限幅）在 ScopeWindow 里的接线测试。

2026-11-23：`chord_from_fb` 恢复开启，前馈按 `k_ff`（0~1）缩放；用例固定
`k_ff=0.3`，期望值 = 实测 + 0.3·k·[l(θ*)−l(θ_now)] + J·δθ。

不起真串口：把 `_send_motor_batch` 换成记录器，只验证「什么基准、下发了什么」：
  1. 误差 0 → 前馈/ PI 都为 0 → 原地保持（不回 origin）；
  2. 每拍 = k_ff 份前馈 + PI，数值对上模型；
  3. kp=0 时只剩前馈；k_ff=0 且 kp=0 才完全不发；
  4. 两轴全关时状态行明说；
  5. 没标定拒启。
"""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import math
import time

import pytest

import wrist.control.coordinates as coordinates
import wrist.control.position as position
import wrist.hardware.p4.protocol as protocol
import wrist.recording.export as exports
import wrist.runtime.workers as workers
import wrist.settings as settings
import wrist.ui.window as scope
from wrist.control.force import STALE_MS
from wrist.control.position import WristCalib
from wrist.geometry.model import PITCH, ROLL, wrist_eval


class _FakeSerial:
    def __init__(self):
        self.frames = []
        self.tx_queue = __import__("queue").Queue()
        self.stop_event = __import__("threading").Event()

    def send(self, data, priority=False):
        self.frames.append(bytes(data))
        return True

    def join(self, timeout=None):
        return None


@pytest.fixture(scope="module")
def win():
    real_load = exports.load_layout_json
    exports.load_layout_json = lambda: {}  # 干净布局，不读用户存档
    from PySide6.QtWidgets import QApplication

    app = QApplication.instance() or QApplication([])
    w = scope.ScopeWindow(default_port="COM_TEST")
    yield w
    w._admit_timer.stop()
    w._zero_timer.stop()
    w._ramp_timer.stop()
    w._cl_timer.stop()
    w.close()
    exports.load_layout_json = real_load
    app.processEvents()


def _prep(w, measured=(1100, 2100, 3100), roll_tgt="0.0", max_step="500"):
    """把窗口摆到"闭环运行中、腕已偏离使能原点"的状态。"""
    w.connected = True
    w.armed = True
    w._lease_blocked = w.estop_latched = False
    w._protect_trip = None
    w.rx_thread = _FakeSerial()
    w.last_servo_abs_all = [0] * 30
    w._cl_mode = "position"
    # 合成标定：三路同号（k=+130380，counts↑=放绳），只验证接线与方向跟随，
    # 与 run_data/scope_exports/wrist_calib.json 的真实逐路 k 无关。
    w.wrist_calib = WristCalib([130380.0] * 3, [0.0, 0.0])
    w._pos_pid_state.reset()
    w._cl_param_cache = None
    w._cl_param_ts = 0.0
    w._cl_tick_count = (
        0  # 与 __init__ 一致；真实路径靠 __init__/start 初始化（回归见 test_tick_without_preset）
    )
    w._cl_tick_ts = None
    w._cl_motor_on = frozenset(settings.SERVO_TARGETS)
    w.cl_edits["k_ff"].setText("0.3")  # 前馈系数固定，用例里按 0.3 算期望
    w.cl_ff_check.setChecked(True)  # 前馈总开关默认开
    w._cl_snap = None  # 强制 _cl_flag 读控件而不是旧快照
    w._motor_origin = {27: 1000, 28: 2000, 29: 3000}
    # 反馈：J16/J17 都在基准 0°（误差只由目标框决定）
    w._enc_filt_raw[16] = 8000.0
    w._enc_filt_raw[17] = 9000.0
    w.angle_baseline[16] = scope.ScopeWindow._axis_deg(16, 8000.0)
    w.angle_baseline[17] = scope.ScopeWindow._axis_deg(17, 9000.0)
    # 电机实测（比使能原点各多 100 counts ⇒ 模拟启动后被挪动），
    from conftest import fresh_wrist_feedback

    fresh_wrist_feedback(w)
    # 上一帧指令仍停在 origin
    for m, v in zip(settings.SERVO_TARGETS, measured):
        w.channels[f"m{m}_abs"].buf.append(0.0, float(v))
        w.targets[m] = w._motor_origin[m]
    w.cl_edits["roll_tgt"].setText(roll_tgt)
    w.cl_edits["pitch_tgt"].setText("0.0")
    w.cl_edits["max_step_f"].setText(max_step)
    w.cl_edits["kp"].setText("0.6")
    w.cl_edits["ki"].setText("0")
    w.cl_edits["kd"].setText("0")
    w.cl_edits["deadband"].setText("0.3")
    w.cl_edits["limit"].setText("25")
    w._tension_last = None  # 守卫不参与
    sent = {}
    w._send_motor_batch = lambda outs: (sent.update(outs), True)[1]
    w._clamp_per_tick = lambda raw: dict(raw)  # 这里不测限幅，直接看律的输出
    return sent


def test_zero_error_holds_measured(win):
    """误差 0：弦=0、δθ=0 ⇒ 目标就是本拍实测（不回 origin）。"""
    sent = _prep(win)
    win._cl_tick()
    assert sent, "应当有下发"
    assert (sent[27], sent[28], sent[29]) == (1100, 2100, 3100), sent


def test_moves_toward_target(win):
    """+2° 目标 ⇒ 每缆 counts 朝 `J_i·δθ` 的方向走（J=−k·R，符号由几何定）。

    2026-12-09：V4 几何把 C2/C3 的 roll 力臂方向翻了过来，原写死的
    「C2 减、C3 增」不再成立。改为按当拍模型 R 动态推期望方向 ——
    这样换几何不用再改本测试，而"往目标方向动"这个性质始终被守住。
    """
    sent = _prep(win, roll_tgt="2.0")
    win._cl_tick()
    from wrist.geometry.model import wrist_eval

    R_roll = wrist_eval(0.0, 0.0).r_m[0]
    k = 130380.0
    # UI +2° → 模型 −2°（MODEL_AXIS_SIGN[ROLL] = −1）；反馈在 0°，故 δθ = kp·(−2°)
    dtheta = 0.6 * position.MODEL_AXIS_SIGN[0] * 2.0
    for i, (motor, base) in enumerate(zip(settings.SERVO_TARGETS, (1100, 2100, 3100))):
        J = -k * R_roll[i] * math.pi / 180.0
        want_up = (J * dtheta) > 0
        assert (sent[motor] > base) == want_up, (motor, sent[motor], base, J * dtheta)


def test_feedforward_scaled_matches_model(win):
    """每拍 = 实测 + k_ff·k·[l(θ*)−l(θ_now)] + J·(kp·e)，k_ff=0.3。

    前馈按系数缩放（模型不可信时只借一部分），限幅在 `_clamp_per_tick`
    （本用例把它 stub 成直通，只看律的输出）。
    """
    sent = _prep(win, roll_tgt="2.0")
    win.cl_edits["kp"].setText("0.3")
    win._cl_param_cache = None
    win._cl_tick()
    k = 130380.0
    kp = 0.3
    k_ff = 0.3
    m_t = wrist_eval(math.radians(-2.0), 0.0)
    m_f = wrist_eval(0.0, 0.0)
    e_deg = -2.0  # UI +2° ⇒ 模型 −2°
    exp = []
    for i, base in enumerate((1100, 2100, 3100)):
        dl = m_t.s_m[ROLL][i] - m_f.s_m[ROLL][i]
        J = -k * m_f.r_m[ROLL][i] * math.pi / 180.0
        exp.append(base + k_ff * k * dl + J * (kp * e_deg))
    assert [sent[27], sent[28], sent[29]] == pytest.approx(exp, abs=1.0), sent


def test_pitch_control_direction_follows_target(win):
    """pitch 回原约定（`AXIS_SIGN[17]=-1`, `PITCH_MODEL_SIGN=+1`）：界面 +2° ⇒ 模型 +2°。"""
    sent = _prep(win, roll_tgt="0.0")
    win.cl_edits["pitch_tgt"].setText("2.0")
    win.cl_edits["kp"].setText("0.3")
    win._cl_param_cache = None
    win._cl_tick()
    k = 130380.0
    kp = 0.3
    k_ff = 0.3
    m_t = wrist_eval(0.0, math.radians(2.0))
    m_f = wrist_eval(0.0, 0.0)
    e_deg = 2.0
    exp = []
    for i, base in enumerate((1100, 2100, 3100)):
        # V4 把总长记在 s_m[ROLL] 行、s_m[PITCH] 恒 0；两轴求和才是绳长。
        dl = (m_t.s_m[ROLL][i] + m_t.s_m[PITCH][i]) - (m_f.s_m[ROLL][i] + m_f.s_m[PITCH][i])
        J = -k * m_f.r_m[PITCH][i] * math.pi / 180.0
        exp.append(base + k_ff * k * dl + J * (kp * e_deg))
    assert [sent[27], sent[28], sent[29]] == pytest.approx(exp, abs=1.0), sent


def test_tick_without_preset_tick_count(win):
    """回归 2026-11-23：真实运行没有预置 `_cl_tick_count`，首拍不能抛异常。

    位置诊断记录曾在自增之前读 `self._cl_tick_count` → 首拍 AttributeError，
    控制线程当场退出（界面还显示运行中，只动一下）。
    """
    _prep(win, roll_tgt="2.0")
    del win._cl_tick_count  # 模拟真实启动：__init__ 给过，但这里强行抹掉
    win._cl_tick()  # 必须不抛（用 getattr 兜底）
    assert win._cl_tick_count >= 0


def test_feedforward_switch_off_means_pure_pid(win):
    """取消「前馈」勾选 ⇒ 纯 PID：输出只剩 J·(kp·e)，与 k_ff 无关。"""
    sent = _prep(win, roll_tgt="2.0")
    win.cl_edits["kp"].setText("0.3")
    win.cl_ff_check.setChecked(False)
    win._cl_param_cache = None
    win._cl_tick()
    k = 130380.0
    kp = 0.3
    m_f = wrist_eval(0.0, 0.0)
    e_deg = -2.0
    exp = []
    for i, base in enumerate((1100, 2100, 3100)):
        J = -k * m_f.r_m[ROLL][i] * math.pi / 180.0
        exp.append(base + J * (kp * e_deg))
    assert [sent[27], sent[28], sent[29]] == pytest.approx(exp, abs=1.0), sent


def test_kp_zero_is_feedforward_only(win):
    """kp=0：只剩 k_ff 份前馈，步长仍非零；k_ff=0 时才是"什么都不动"。"""
    s_ff = _prep(win, roll_tgt="2.0")
    win.cl_edits["kp"].setText("0")
    win._cl_param_cache = None
    win._cl_tick()
    assert abs(s_ff[28] - 2100) > 10, s_ff
    s_zero = _prep(win, roll_tgt="2.0")
    win.cl_edits["kp"].setText("0")
    win.cl_edits["k_ff"].setText("0")
    win._cl_param_cache = None
    win._cl_tick()
    assert (s_zero[27], s_zero[28], s_zero[29]) == (1100, 2100, 3100), s_zero


def test_target_does_not_accumulate_when_measured_is_stuck(win):
    """实测不动时，目标也不能每拍 +max_step 一路累加（2026-11-23 现场）。

    限幅加在"本拍走多少"（out − 实测）上：step 恒被削到 max_step，
    目标 = 实测 + step 也就恒定；实测动起来目标才跟着走。
    """
    sent = _prep(win, roll_tgt="10.0", max_step="20")
    win._cl_tick()
    first = dict(sent)
    for _ in range(5):
        win._cl_tick()
    assert dict(sent) == first, (first, sent)
    for m, base in zip(settings.SERVO_TARGETS, (1100, 2100, 3100)):
        assert abs(sent[m] - base) <= 20, sent


def test_axis_both_off_says_so(win):
    """两个轴都取消：不再假装在控，状态行明说。"""
    _prep(win)
    win.cl_roll_check.setChecked(False)
    win.cl_pitch_check.setChecked(False)
    for _ in range(7):
        win._cl_tick()
    assert "两轴均关" in win.cl_status.text(), win.cl_status.text()
    win.cl_roll_check.setChecked(True)
    win.cl_pitch_check.setChecked(True)


def test_position_gate_requires_calib(win):
    """没标定就拒启（k 与 R 是角度→counts 的唯一来源）。"""
    _prep(win)
    win.wrist_calib = None
    reason = win._start_cl_gate_reason()
    assert reason and "标定" in reason, reason


def test_no_variant_switch_left(win):
    """旧的两档已移除：界面上不再有位置环结构下拉框。"""
    assert not hasattr(win, "pos_loop_combo")
    assert win._pos_loop_name() == "PID+前馈"


def test_default_calibration_when_file_missing(win, monkeypatch):
    """没有 wrist_calib.json 时用内建默认：k = K_DEFAULT_SIGN × K_NOMINAL_ABS。

    2026-12-08 起符号源统一为 `K_DEFAULT_SIGN`（不再从「trim方向」反推，
    那是循环依赖：trim_sign 由 k 推导，k 又由 trim_sign 推导）。
    """
    monkeypatch.setattr(exports, "load_named_json", lambda name: None)
    win._load_wrist_calib(quiet=True)
    assert win.wrist_calib is not None
    for got, sign, nom in zip(
        win.wrist_calib.k_counts_per_m, settings.K_DEFAULT_SIGN, position.K_NOMINAL_ABS
    ):
        assert got == pytest.approx(sign * nom)
    assert win.wrist_calib.zero_offset_deg == [0.0, 0.0]


def test_trim_sign_is_derived_from_k(win, monkeypatch):
    """「trim方向」由 k 推导：sign(trim_sign) = −sign(k)，逐路（唯一符号源）。

    反向验证：改标定 k 后，trim_sign 跟着变 —— 这确保"改一处两处都对"，
    不会再出现 2026-12-08 那种"k 改了、trim_sign 被存档覆盖回旧值"的正反馈。
    """
    win.wrist_calib = WristCalib([+1e5, -1e5, -1e5], [0.0, 0.0])
    assert win._force_trim_sign() == [-1, +1, +1]
    win.wrist_calib = WristCalib([-1e5, +1e5, +1e5], [0.0, 0.0])
    assert win._force_trim_sign() == [+1, -1, -1]


@pytest.fixture
def c1_position(win):
    sent = _prep(win)
    win.cl_mode_combo.setCurrentIndex(win.cl_mode_combo.findData("c1_position"))
    win.wrist_calib = WristCalib([-108649.77, -118527.03, -118527.03], [0.0, 0.0])
    win._c1_position_state.reset()
    win._c1_angle_state.reset()
    win._c1_diag_rows.clear()
    fields = {
        "roll_tgt": "0",
        "pitch_tgt": "0",
        "pos_kp": "0.2",
        "pos_ki": "0",
        "pos_kd": "0",
        "pos_ff": "0",
        "pos_step": "5",
        "pos_ff_pitch": "0",
        "c1_pos_target": "5",
        "c1_pos_kp": "15",
        "c1_pos_ki": "0",
        "c1_pos_kd": "0",
        "c1_pos_ff": "0",
        "c1_pos_step": "50",
        "c1_pos_max_n": "25",
    }
    for key, value in fields.items():
        win._c1_position_edits[key].setText(value)
    now = time.perf_counter()
    win._cl_stop_request = None
    win.t0 = now
    for j in (16, 17):
        win.channels[f"enc_raw_{j}"].buf.append(0.0, win._enc_filt_raw[j])
    win._tension_last = (now, [5.0, 2.0, 2.0])
    yield win, sent
    win.cl_mode_combo.setCurrentIndex(win.cl_mode_combo.findData("position"))
    win.cl_return_cable_combo.setCurrentIndex(0)
    for row in win._hybrid_pi_edits:
        for edit in row:
            edit.clear()
    for check in win._hybrid_ff_checks:
        check.setChecked(True)


def test_c1_position_displays_all_three_tensions(c1_position):
    """混合模式也必须显示三缆真值（2026-11-23 撤销"C2/C3 置 NaN"）。

    控制仍只用 C1，但缆卡 / τ=R·f / 张紧 t / 曲线吃的是三缆真值；
    再置 NaN 会把 C1 的好数据一起毒成 NaN，观测台就只剩 C1 可看。
    """
    w, _ = c1_position
    w._tension_feed((-1000, -2000, -3000, 0, 0, 0, 0, 0))
    f1, f2, f3 = w._tension_last[1]
    assert all(math.isfinite(v) for v in (f1, f2, f3))
    assert f1 > 0.0 and f2 > 0.0 and f3 > 0.0  # 受拉为正
    # 三缆都进了通道缓冲（观测台走势图/曲线数据源）
    for i, expect in enumerate((f1, f2, f3), start=1):
        assert w.channels[f"tension_f{i}"].buf.last() == pytest.approx(expect)


@pytest.mark.parametrize("c1", [4.0, 6.0])
def test_c1_position_tension_controls_only_c1(c1_position, c1):
    w, sent = c1_position
    w._tension_last = (time.perf_counter(), [c1, 2.0, 2.0])
    assert w._start_cl_gate_reason() is None
    w._cl_tick()
    expected = 1100 + round(15 * (5.0 - c1))
    assert sent == {27: expected, 28: 2100, 29: 3100}


@pytest.mark.parametrize("axis", ["roll", "pitch"])
def test_c1_position_angle_targets_control_only_c2_c3(c1_position, axis):
    """角度目标只驱动 C2/C3，C1 保持不动（张力环负责）。

    2026-12-09：方向不再写死（V4 把 roll 力臂方向翻了过来），
    改为按当拍模型 R 推 —— `Δcounts_i = J_i·δθ`，J=−k·R。
    """
    w, sent = c1_position
    w._c1_position_edits[f"{axis}_tgt"].setText("2.0")
    w._c1_position_edits["pos_step"].setText("100")  # 放大步长，避免被 5c 闸门吃掉
    w._cl_tick()
    assert sent[27] == 1100, "C1 不该被角度环驱动"

    import math as _m

    from wrist.geometry.model import wrist_eval as _wrist_eval

    k = w.wrist_calib.k_counts_per_m
    axis_idx = 0 if axis == "roll" else 1
    R_row = _wrist_eval(0.0, 0.0).r_m[axis_idx]
    # 目标 +2°：roll 经 MODEL_AXIS_SIGN 取反，pitch 原样
    dtheta = 0.2 * (
        position.MODEL_AXIS_SIGN[0] * 2.0 if axis == "roll" else coordinates.pitch_model_deg(2.0)
    )
    for cable, motor, base in ((1, 28, 2100), (2, 29, 3100)):
        J = -k[cable] * R_row[cable] * _m.pi / 180.0
        want_up = (J * dtheta) > 0
        assert (sent[motor] > base) == want_up, (motor, sent[motor], base, J * dtheta)


@pytest.mark.parametrize(
    ("sample_age", "c1", "reason"),
    [(STALE_MS / 1000.0 + 0.5, 5.0, "过期"), (0.0, math.nan, "无效"), (0.0, 30.0, "过载")],
)
def test_c1_position_stops_before_sending_on_bad_tension(
    c1_position, monkeypatch, sample_age, c1, reason
):
    w, sent = c1_position
    w._tension_last = (time.perf_counter() - sample_age, [c1, 2.0, 2.0])
    assert reason in w._start_cl_gate_reason()
    w._cl_tick()
    assert reason in w._cl_stop_request
    if reason == "过载":
        assert w.estop_latched and w.rx_thread.frames == [protocol.build_stop_cmd()]
    assert not sent


def test_c1_position_rejects_stale_motor_feedback(c1_position, monkeypatch):
    w, sent = c1_position
    w.channels["m28_abs"].buf.append(-(STALE_MS / 1000.0 + 0.5), 2100)
    stopped = []
    monkeypatch.setattr(w, "_stop_closed_loop", stopped.append)
    w._cl_tick()
    assert stopped and "m28_abs" in stopped[0] and "过期" in stopped[0]
    assert not sent


def test_c1_position_can_start_and_stop_from_panel(c1_position, monkeypatch):
    w, sent = c1_position

    class OneTick:
        def __init__(self, window, period_s):
            self.window = window

        def start(self):
            self.window._cl_tick()

        def stop(self):
            pass

        def wait(self, timeout):
            return True

    monkeypatch.setattr(workers, "_ClLoopThread", OneTick)
    w._tension_last = (time.perf_counter(), [4.0, 2.0, 2.0])
    w.cl_btn.click()
    try:
        assert w.cl_enabled
        assert w._c1_position_params.c1.target_n == 5.0
        assert sent == {27: 1115}
        assert w.targets[28] == 2100 and w.targets[29] == 3100
    finally:
        if w.cl_enabled:
            w.cl_btn.click()
    assert not w.cl_enabled


def test_c1_position_ignores_other_modes_tuning(c1_position):
    w, sent = c1_position
    w._c1_position_edits["roll_tgt"].setText("2")
    w.cl_edits["roll_tgt"].setText("-10")
    w.cl_edits["kp"].setText("0")
    w.cl_edits["max_step_f"].setText("200")
    w.cl_edits["k_ff"].setText("1")
    w.cl_ff_check.setChecked(True)
    w._cl_tick()
    # 2026-12-09：方向随几何变（V4 把 roll 力臂翻了过来），只断言幅度 ——
    # 本测试要守的是「混合模式不吃位置模式的调参」，不是某根电缆的走向。
    assert sent[27] == 1100
    assert abs(sent[28] - 2100) == 5 and abs(sent[29] - 3100) == 5, sent
    assert not w._pos_pid_state.primed
    assert w._c1_angle_state.primed


def test_c1_position_feedforward_channels_are_independent(c1_position):
    w, sent = c1_position
    w._c1_position_edits["pos_kp"].setText("0")
    w._c1_position_edits["pos_ff_pitch"].setText("0.25")
    w._c1_position_edits["pitch_tgt"].setText("2")
    w._cl_tick()
    assert sent == {27: 1100, 28: 2105, 29: 3105}
    assert w._c1_diag_rows[-1][14] == 0.0  # C1 FF 关闭

    w._c1_position_edits["pos_ff_pitch"].setText("0")
    w._c1_position_edits["c1_pos_ff"].setText("0.5")
    w._enc_filt_raw[17] -= 2.0  # 模型 pitch 变大，C1 绳路变长
    sent.clear()
    w._cl_tick()
    assert sent[27] < 1100  # counts 减小为放绳
    assert sent[28] == 2100 and sent[29] == 3100
    assert w._c1_diag_rows[-1][14] < 0.0


def test_c1_position_exports_its_own_diagnostics(c1_position, monkeypatch):
    w, _ = c1_position
    w._cl_tick()
    w._cl_tick()
    exported = {}

    def capture(name, **kwargs):
        exported.update(name=name, **kwargs)
        return name

    monkeypatch.setattr(exports, "dump_csv", capture)
    w._export_diag_csv()
    assert exported["name"].startswith("diag_c1_position_")
    assert len(exported["header"]) == len(exported["columns"])
    columns = dict(zip(exported["header"], exported["columns"]))
    assert columns["c1_n"] == columns["c1_target_n"] == [5.0, 5.0]
    assert columns["c1_ff_c"] == [0.0, 0.0]


def test_hybrid_scales_each_axis_feedforward_independently(c1_position, monkeypatch):
    w, sent = c1_position
    fields = {
        "roll_tgt": "2",
        "pitch_tgt": "3",
        "pos_ff": "0.2",
        "pos_ff_pitch": "0.7",
        "pos_kp": "0",
        "pos_step": "1000",
    }
    for key, value in fields.items():
        w._c1_position_edits[key].setText(value)
    w._cl_tick()

    target = wrist_eval(
        math.radians(position.MODEL_AXIS_SIGN[0] * 2), math.radians(coordinates.pitch_model_deg(3))
    )
    actual = wrist_eval(0.0, 0.0)
    # 单段几何下逐轴弦要沿单轴探测求（s_m[PITCH] 恒 0，不能直接相减）
    roll_only = wrist_eval(math.radians(position.MODEL_AXIS_SIGN[0] * 2), 0.0)

    def total(out, i):
        return out.s_m[0][i] + out.s_m[1][i]

    assert sent[27] == 1100
    for i, motor in ((1, 28), (2, 29)):
        roll_delta = total(roll_only, i) - total(actual, i)
        pitch_delta = total(target, i) - total(roll_only, i)
        counts = w.wrist_calib.k_counts_per_m[i] * (0.2 * roll_delta + 0.7 * pitch_delta)
        assert sent[motor] == round(1100 + 1000 * i + counts)

    w._cl_tick()
    exported = {}
    monkeypatch.setattr(exports, "dump_csv", lambda name, **kw: exported.update(kw) or name)
    w._export_diag_csv()
    columns = dict(zip(exported["header"], exported["columns"]))
    assert columns["roll_ff_gain"] == [0.2, 0.2]
    assert columns["pitch_ff_gain"] == [0.7, 0.7]


def test_hybrid_accepts_high_pi_gains_with_output_limits(c1_position):
    w, sent = c1_position
    fields = {
        "roll_tgt": "2",
        "pos_kp": "8",
        "pos_ki": "150",
        "c1_pos_kp": "12000",
        "c1_pos_ki": "14000",
    }
    for key, value in fields.items():
        w._c1_position_edits[key].setText(value)
    for edit, value in zip(w._hybrid_pi_edits[1], ("9", "110", "7", "120")):
        edit.setText(value)
    params = w._read_c1_position_params()
    assert (params.c1.kp, params.c1.ki) == (12000, 14000)
    assert params.angles.cable_pi[1] == ((9, 110), (7, 120))
    assert params.angles.cable_pi[2] == ((8, 150), (8, 150))

    w._tension_last = (time.perf_counter(), [4.0, 2.0, 2.0])
    w._cl_tick()
    assert sent[27] - 1100 == 50
    assert abs(sent[28] - 2100) == abs(sent[29] - 3100) == 5

    w._hybrid_pi_edits[1][0].setText("inf")
    assert w._read_c1_position_params() is None
    w._hybrid_pi_edits[1][0].clear()
    w._c1_position_edits["pos_kp"].setText("-1")
    assert w._read_c1_position_params() is None


def test_c1_position_layout_keeps_separate_gains(c1_position, monkeypatch):
    w, _ = c1_position
    w.cl_edits["kp"].setText("0.7")
    w._c1_position_edits["pos_kp"].setText("0.31")
    w._c1_position_edits["c1_pos_ff"].setText("0.2")
    saved = {}
    monkeypatch.setattr(exports, "save_layout_json", saved.update)
    monkeypatch.delenv("QT_QPA_PLATFORM")
    w._save_layout()
    assert saved["cl_params"]["kp"] == "0.7"
    assert "c1_pos_ff" not in saved["cl_params"]
    assert saved["c1_position_params"]["pos_kp"] == "0.31"
    assert saved["c1_position_params"]["c1_pos_ff"] == "0.2"

    w._c1_position_edits["pos_kp"].setText("0")
    monkeypatch.setattr(exports, "load_layout_json", lambda: saved)
    w._load_layout()
    assert w._read_c1_position_params().angles.kp == pytest.approx(0.31)
    assert w._read_c1_position_params().c1.ff_gain == pytest.approx(0.2)


def test_hybrid_migrates_old_shared_feedforward_gain(c1_position, monkeypatch):
    w, _ = c1_position
    monkeypatch.setattr(
        exports, "load_layout_json", lambda: {"c1_position_params": {"pos_ff": "0.4"}}
    )
    w._load_layout()
    assert w._read_c1_position_params().angles.ff_axis_gains == (0.4, 0.4)


def test_hybrid_stops_on_angle_cable_overload(c1_position, monkeypatch):
    """混合模式必须受统一张力守卫保护（C2/C3 是角度绳，没有自己的上限检查）。

    2026-12-09 回归：此前 c1_position 分支在 `_cl_tick_body` 里先 return，
    整段绕开 `_tension_guard` —— 实测 C3 到 77.7 N（fmax=26）仍不停环。
    """
    w, sent = c1_position
    w._tension_last = (time.perf_counter(), [5.0, 5.0, 77.7])
    w._cl_tick()
    assert w.estop_latched and "过载" in w._cl_stop_request
    assert w.rx_thread.frames == [protocol.build_stop_cmd()]
    assert not sent, "过载时不应继续下发"


def test_hybrid_sends_when_tension_normal(c1_position):
    """正常张力下混合模式照常下发（守卫不能误停）。"""
    w, sent = c1_position
    w._tension_last = (time.perf_counter(), [5.0, 4.0, 4.0])
    w._cl_param_cache = None
    w._c1_position_params = None
    w._cl_tick()
    assert sent, "正常工况应下发"


@pytest.mark.parametrize("selected", [1, 2])
def test_hybrid_routes_selected_tension_to_its_motor(c1_position, monkeypatch, selected):
    w, sent = c1_position
    w.cl_return_cable_combo.setCurrentIndex(selected)
    w._c1_position_edits["c1_pos_kp"].setText("10")
    w._c1_position_edits["c1_pos_step"].setText("30")
    samples = [2.0] * 3
    samples[selected] = 4.0
    w._tension_last = (time.perf_counter(), samples)
    assert w._start_cl_gate_reason() is None
    w._cl_tick()
    expected = {27: 1100, 28: 2100, 29: 3100}
    expected[27 + selected] += 10
    assert sent == expected

    sent.clear()
    samples[selected] = math.nan
    samples[0] = 4.0
    w._tension_last = (time.perf_counter(), samples)
    stopped = []
    monkeypatch.setattr(w, "_stop_closed_loop", stopped.append)
    w._cl_tick()
    assert stopped and f"C{selected + 1} 张力读数无效" in stopped[0]
    assert not sent


@pytest.mark.parametrize("axis", [0, 1])
def test_hybrid_c2_return_axis_ff_and_cable_pi_are_independent(c1_position, axis):
    """C2 当返回缆时：只有两根角度缆动，返回缆不动；分轴前馈与逐缆 PI 各自独立。

    2026-12-09：不再断言"具体哪根电缆动" —— V4 下 C1 的 roll 力臂只有
    8e-5 m/rad（C1 是 pitch 缆），roll 目标几乎推不动它，这是几何事实。
    改为断言可移植的性质：返回缆不动、至少一根角度缆动。
    """
    w, _ = c1_position
    w.cl_return_cable_combo.setCurrentIndex(1)  # C2 当返回缆
    w._tension_last = (time.perf_counter(), [2.0, 5.0, 2.0])
    w._c1_position_edits[("pos_ff", "pos_ff_pitch")[axis]].setText("0.5")
    w._c1_position_edits["pos_step"].setText("100")
    w._c1_position_edits[("roll_tgt", "pitch_tgt")[axis]].setText("2")
    for cable in (0, 2):
        for edit in w._hybrid_pi_edits[cable]:
            edit.setText("0")
    w._hybrid_ff_checks[axis].setChecked(False)
    # 用 C3（另一根角度缆）承载逐缆 PI：V4 下 C1 的 roll 力臂仅 8e-5，
    # roll 目标推不动它 —— 拿 C1 验会把"力臂小"误判成"PI 没接上"。
    w._hybrid_pi_edits[2][axis * 2].setText("1")
    w._cl_tick()
    assert w.targets[28] == 2100, "返回缆 C2 不该被角度环驱动"
    assert any(w.targets[m] != b for m, b in ((27, 1100), (29, 3100))), (
        "至少一根角度缆应被逐缆 PI 推动"
    )

    w._hybrid_ff_checks[axis].setChecked(True)
    w._cl_tick()
    assert w.targets[28] == 2100, "返回缆在开前馈后仍不该动"
    assert any(w.targets[m] != b for m, b in ((27, 1100), (29, 3100))), "开前馈后角度缆应继续被推动"


def test_hybrid_uses_angle_cables_for_rank_check(c1_position, monkeypatch):
    w, _ = c1_position
    from types import SimpleNamespace

    result = SimpleNamespace(
        math_valid=True, angle_in_range=True, r_m=((1.0, 0.0, 0.0), (0.0, 1.0, 2.0))
    )
    # 本测试隔离两根角度绳的秩判定；该合成矩阵本身没有全正预紧方向。
    monkeypatch.setattr(w, "_force_geo", lambda *unused: (result, None))
    assert w._c1_position_geometry(0, 0, 0) is None
    assert w._c1_position_geometry(0, 0, 1) is result
    assert w._c1_position_geometry(0, 0, 2) is result


def test_hybrid_role_profiles_and_position_settings_survive_reload(c1_position, monkeypatch):
    w, _ = c1_position
    w._c1_position_edits["c1_pos_kp"].setText("12")
    w.cl_return_cable_combo.setCurrentIndex(1)
    w._c1_position_edits["c1_pos_kp"].setText("23")
    w._c1_position_edits["c1_pos_ki"].setText("4")
    w._hybrid_pi_edits[2][3].setText("1.5")
    w._c1_position_edits["pos_ff"].setText("0.2")
    w._c1_position_edits["pos_ff_pitch"].setText("0.7")
    w._hybrid_ff_checks[1].setChecked(False)

    saved = {}
    monkeypatch.setattr(exports, "save_layout_json", saved.update)
    monkeypatch.delenv("QT_QPA_PLATFORM")
    w._save_layout()
    saved_layout = dict(saved)
    assert saved_layout["c1_position_params"]["c1_pos_kp"] == "12"
    w.cl_return_cable_combo.setCurrentIndex(0)
    assert w._read_c1_position_params().c1.kp == 12
    monkeypatch.setattr(exports, "load_layout_json", lambda: saved_layout)
    w._load_layout()
    params = w._read_c1_position_params()
    assert params.return_cable == 1
    assert (params.c1.kp, params.c1.ki) == (23, 4)
    assert params.angles.cable_pi[2][1][1] == 1.5
    assert params.angles.ff_axes == (True, False)
    assert params.angles.ff_axis_gains == (0.2, 0.7)

    w.cl_enabled = True
    try:
        w.cl_return_cable_combo.setCurrentIndex(2)
        assert w.cl_return_cable_combo.currentIndex() == w._hybrid_return_index == 1
    finally:
        w.cl_enabled = False


def test_hybrid_c2_return_routes_targets_and_diagnostics(c1_position, monkeypatch):
    w, _ = c1_position
    w.cl_return_cable_combo.setCurrentIndex(1)
    w._tension_last = (time.perf_counter(), [1.0, 4.0, 3.0])
    monkeypatch.setattr(w, "_c1_test_override", lambda params: (params, -1, "sine", "test", False))
    monkeypatch.setattr(w, "_sine_log_fp", object())
    samples = []
    monkeypatch.setattr(w, "_sine_log_row", lambda *args, **kw: samples.append((args, kw)))
    w._cl_tick()
    w._cl_tick()
    assert samples[-1][0][2][1] == 5.0
    assert math.isnan(samples[-1][0][2][0])
    assert tuple(samples[-1][0][3]) == (1.0, 4.0, 3.0)
    assert samples[-1][1]["c1_tgt"] is None

    exported = {}
    monkeypatch.setattr(exports, "dump_csv", lambda name, **kw: exported.update(kw) or name)
    w._export_diag_csv()
    cols = dict(zip(exported["header"], exported["columns"]))
    assert cols["return_cable"] == [2, 2]
    assert cols["return_target_n"] == [5.0, 5.0]
    assert cols["return_n"] == cols["c2_n"] == [4.0, 4.0]
    assert cols["c1_n"] == [1.0, 1.0]
    assert all(math.isnan(value) for value in cols["c1_target_n"])

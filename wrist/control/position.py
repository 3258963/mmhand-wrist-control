"""腕部位置环。角度误差和可选绳长差转换成三个绝对位置目标（counts）。

运行入口 wrist_control_step_pid 以本拍实测位置为基准。feedforward=False 关闭
起点式前馈，chord_from_fb 单独控制从实测姿态到目标姿态的绳长补偿。
"""

from __future__ import annotations

import math

from wrist.geometry.model import (
    LOW_PITCH_LIMIT_DEG,
    PITCH,
    RANGE_DEG,
    ROLL,
    wrist_eval,
)

MOTOR_COUNT = 3  # M27, M28, M29


class WristControlParams:
    """控制参数快照。每周期由调用方从 UI/配置读出并填充。

    ki/kd 只服务位置环（wrist_control_step_pid）；张力内环另有增益参数。
    """

    __slots__ = (
        "origin",
        "gain_roll",
        "gain_pitch",
        "kp",
        "ki",
        "kd",
        "deadband_deg",
        "target_limit_deg",
        "soft_limit",
        "i_limit_deg",
        "d_filter_alpha",
        "max_step",
        "k_ff",
        "max_step_roll",
        "max_step_pitch",
        "cable_pi",
        "ff_axes",
        "ff_axis_gains",
    )

    def __init__(self):
        self.origin = [0] * MOTOR_COUNT
        self.gain_roll = [0.0] * MOTOR_COUNT
        self.gain_pitch = [0.0] * MOTOR_COUNT
        self.kp = 0.0
        self.ki = 0.0  # 1/s，积分项（关节角域）
        self.kd = 0.0  # s，微分项（作用在反馈上，见 wrist_control_step_pid）
        self.deadband_deg = 0.0
        self.target_limit_deg = 90.0
        self.soft_limit = 5000
        self.i_limit_deg = 25.0  # 积分项的等效角上限：|ki·∫e| ≤ 此值（防 windup）
        self.d_filter_alpha = 0.25  # 微分一阶低通系数（1=不滤；0=微分恒 0）
        self.max_step = 20.0  # 每拍步长上限 [counts]（调用方 clamp 用；law 不读）
        self.k_ff = 1.0  # 绳长前馈系数 0~1（只对 chord_from_fb 生效）
        self.max_step_roll = 0.0  # 分轴每拍限幅 [counts]，0=不限（用 max_step 兜底）
        self.max_step_pitch = 0.0
        self.cable_pi = None  # 可选，每缆按 Roll/Pitch 保存 (kp, ki)
        self.ff_axes = (True, True)  # 仅开关几何前馈，角度反馈仍工作
        self.ff_axis_gains = None  # 可选，增量式前馈的 (Roll 系数, Pitch 系数)


def clampf(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def clampi(v: int, lo: int, hi: int) -> int:
    return lo if v < lo else (hi if v > hi else v)


def shortest_angle_delta(cur_deg: float, base_deg: float) -> float:
    """最短角差，结果落在 (-180, 180]。"""
    return (cur_deg - base_deg + 180.0) % 360.0 - 180.0


# 状态标志（位掩码）。硬错误 = FLAG_NONFINITE / FLAG_GEOM_INVALID：
# 返回 out=None，调用方必须保持上一目标，不得发送 origin（会引起运动）。
FLAG_OK = 0
FLAG_TARGET_CLAMPED = 1 << 0  # 目标角被限幅/模型行程/低置信区钳制
FLAG_LOW_PITCH = 1 << 1  # 最终 pitch 目标 ≤ −24°（低置信区，进区即提示）
FLAG_FEEDBACK_CLAMPED = 1 << 2  # 反馈角被钳入模型行程
FLAG_GEOM_INVALID = 1 << 3  # 模型求值失败（段长退化/非有限）
FLAG_NONFINITE = 1 << 4  # 输入非有限
FLAG_I_CLAMPED = 1 << 5  # 积分项顶到 i_limit_deg（windup 保护生效，输出仍可用）


class WristPidState:
    """位置环 PID 状态（纯数据，可逐字段译成 C 静态结构）。

    - integ_deg：∫e dt（deg·s），按轴存；两轴共用同一组 ki/kd 增益；
    - d_filt_deg_s：一阶低通后的 −dθ_fb/dt（deg/s），微分作用在反馈上，
      这样改目标框不会砸出微分尖峰（目标阶跃只在 P 项上体现）；
    - prev_fb_deg / primed：上一拍反馈，首拍无微分。
    """

    __slots__ = ("integ_deg", "cable_integ_deg", "d_filt_deg_s", "prev_fb_deg", "primed")

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.integ_deg = [0.0, 0.0]
        self.cable_integ_deg = [[0.0, 0.0] for _ in range(MOTOR_COUNT)]
        self.d_filt_deg_s = [0.0, 0.0]
        self.prev_fb_deg = [0.0, 0.0]
        self.primed = False


class WristCalib:
    """腕部标定快照：每电机收放系数 k（counts/m，带符号）+ 模型零偏 δ（deg）。

    δ 语义：基线零位（PC angle_baseline）对应的模型角。θ_model = θ_rel + δ
    是全链唯一校正点；δ 只能来自机械基准，不得与几何系数一起拟合。
    """

    __slots__ = ("k_counts_per_m", "zero_offset_deg")

    def __init__(self, k_counts_per_m, zero_offset_deg):
        self.k_counts_per_m = [float(v) for v in k_counts_per_m]
        self.zero_offset_deg = [float(v) for v in zero_offset_deg]


COUNTS_PER_REV = 4096.0
SPOOL_RADIUS_M = (0.006, 0.0055, 0.0055)  # C1 / C2 / C3，米
K_NOMINAL_ABS = tuple(COUNTS_PER_REV / (2.0 * math.pi * r) for r in SPOOL_RADIUS_M)

SERVO_LEAD_GAIN_S = 9.8
MODEL_AXIS_SIGN = (-1.0, 1.0)  # (ROLL, PITCH)


def parse_wrist_calib(data):
    """解析 wrist_calib.json 内容 -> (WristCalib, None) | (None, 原因)。

    格式：{"version":1,"k_counts_per_m":[3 带符号],"zero_offset_deg":[2]（可缺省=0）}。
    校验：version==1、k 长度 3 且全部有限非零、δ 长度 2 且有限。
    不静默吞错：任何字段缺失/类型错/值非法都返回明确原因。
    """
    if not isinstance(data, dict):
        return None, "标定文件内容不是 JSON 对象"

    version = data.get("version")
    if version != 1:
        return None, f"version 不支持：{version!r}（需要 1）"

    def _finite_list(key, n):
        """取 key 字段 -> (list[float] | None, 原因 | None)。"""
        if key not in data:
            return None, f"缺少字段 {key}"
        vals = data[key]
        if not isinstance(vals, (list, tuple)) or len(vals) != n:
            return None, f"{key} 需为长度 {n} 的数组"
        try:
            out = [float(v) for v in vals]
        except (TypeError, ValueError):
            return None, f"{key} 含非数值"
        if not all(math.isfinite(v) for v in out):
            return None, f"{key} 含 NaN/Inf"
        return out, None

    k, err = _finite_list("k_counts_per_m", 3)
    if err:
        return None, err
    if any(v == 0.0 for v in k):
        return None, "k_counts_per_m 含 0：未标定或文件损坏"

    if "zero_offset_deg" in data:
        d, err = _finite_list("zero_offset_deg", 2)
        if err:
            return None, err
    else:
        d = [0.0, 0.0]
    return WristCalib(k, d), None


def wrist_control_step_pid(
    p: WristControlParams,
    calib: WristCalib,
    state: "WristPidState | None",
    roll_deg: float,
    pitch_deg: float,
    roll_tgt_deg: float,
    pitch_tgt_deg: float,
    dt: float,
    feedforward: bool = True,
    base_counts=None,
    roll_enabled: bool = True,
    pitch_enabled: bool = True,
    ref_roll_deg: float | None = None,
    ref_pitch_deg: float | None = None,
    chord_from_fb: bool = False,
    measured_geometry: bool = False,
) -> tuple:
    """根据模型角度误差和绳长差计算三台电机的绝对位置（counts）。

    角度用度，dt 用秒。base_counts 指定本拍基准。chord_from_fb 单独开启
    实测姿态到目标姿态的绳长补偿。两轴的零点偏移和使能分别处理。
    返回目标和标志。目标为 None 时调用方需停止本拍输出。
    """
    ins = (roll_deg, pitch_deg, roll_tgt_deg, pitch_tgt_deg)
    if not all(math.isfinite(v) for v in ins):
        return None, FLAG_NONFINITE
    if not all(math.isfinite(v) for v in calib.k_counts_per_m) or not all(
        math.isfinite(v) for v in calib.zero_offset_deg
    ):
        return None, FLAG_NONFINITE
    if (ref_roll_deg is not None and not math.isfinite(ref_roll_deg)) or (
        ref_pitch_deg is not None and not math.isfinite(ref_pitch_deg)
    ):
        return None, FLAG_NONFINITE
    if not math.isfinite(dt) or dt < 0.0:
        return None, FLAG_NONFINITE
    if not feedforward:
        if (
            not isinstance(base_counts, (list, tuple))
            or len(base_counts) != MOTOR_COUNT
            or not all(math.isfinite(v) for v in base_counts)
        ):
            return None, FLAG_NONFINITE

    flags = FLAG_OK
    dr, dp = calib.zero_offset_deg

    # 目标钳制：UI 限幅 ∩ 模型行程；pitch 抬底到低置信区边界 −24°。
    lim = p.target_limit_deg
    lo_r = max(-lim, RANGE_DEG[ROLL][0])
    hi_r = min(lim, RANGE_DEG[ROLL][1])
    lo_p = max(-lim, RANGE_DEG[PITCH][0])
    hi_p = min(lim, RANGE_DEG[PITCH][1])
    rt = clampf(roll_tgt_deg, lo_r, hi_r)
    pt = clampf(pitch_tgt_deg, lo_p, hi_p)
    if rt != roll_tgt_deg or pt != pitch_tgt_deg:
        flags |= FLAG_TARGET_CLAMPED
    if pt <= LOW_PITCH_LIMIT_DEG:
        pt = max(pt, LOW_PITCH_LIMIT_DEG)
        flags |= FLAG_LOW_PITCH

    # 混合模式已对实测姿态完成力封闭和行程校验，角度绳和复位绳使用相同的 R。
    # 纯位置环保持原反馈范围，两个模式的目标限幅均不变。
    rf, pf = roll_deg, pitch_deg
    if not measured_geometry:
        rf = clampf(roll_deg, RANGE_DEG[ROLL][0], RANGE_DEG[ROLL][1])
        pf = clampf(pitch_deg, RANGE_DEG[PITCH][0], RANGE_DEG[PITCH][1])
        if rf != roll_deg or pf != pitch_deg:
            flags |= FLAG_FEEDBACK_CLAMPED

    # deg → rad 仅此一处（目标/反馈/参考一并转换，θ_model = θ_rel + δ）。
    # 调用方已按 MODEL_AXIS_SIGN 将界面角转换成模型角。
    t_r = math.radians(rt + dr)
    t_p = math.radians(pt + dp)
    fb_r = math.radians(rf + dr)
    fb_p = math.radians(pf + dp)
    ref_r = math.radians((ref_roll_deg if ref_roll_deg is not None else 0.0) + dr)
    ref_p = math.radians((ref_pitch_deg if ref_pitch_deg is not None else 0.0) + dp)

    out_t = wrist_eval(t_r, t_p)
    out_ref = wrist_eval(ref_r, ref_p)
    out_fb = wrist_eval(fb_r, fb_p)
    if not (out_t.math_valid and out_ref.math_valid and out_fb.math_valid):
        return None, flags | FLAG_GEOM_INVALID

    e_roll = rt - rf
    e_pitch = pt - pf
    if -p.deadband_deg <= e_roll <= p.deadband_deg:
        e_roll = 0.0
    if -p.deadband_deg <= e_pitch <= p.deadband_deg:
        e_pitch = 0.0

    # 关节角域 PID → 虚拟角修正 δθ（deg）

    # state=None：旧接口，退化为纯 P（不读 ki/kd、不写状态）。
    if state is not None:
        # 微分作用在反馈上：−dθ_fb/dt，改目标框不会砸出微分尖峰。
        if state.primed and dt > 0.0:
            raw_d_r = -(rf - state.prev_fb_deg[0]) / dt
            raw_d_p = -(pf - state.prev_fb_deg[1]) / dt
        else:
            raw_d_r = 0.0
            raw_d_p = 0.0
        a = p.d_filter_alpha
        if a >= 1.0:
            state.d_filt_deg_s[0] = raw_d_r
            state.d_filt_deg_s[1] = raw_d_p
        elif a > 0.0:
            state.d_filt_deg_s[0] += a * (raw_d_r - state.d_filt_deg_s[0])
            state.d_filt_deg_s[1] += a * (raw_d_p - state.d_filt_deg_s[1])
        state.prev_fb_deg = [rf, pf]
        state.primed = True

    # 共用档只积一次；逐缆档各存两个积分，互相调整 Ki 不会改写另一缆的积分。
    gain_rows = p.cable_pi if p.cable_pi is not None else (((p.kp, p.ki),) * 2,)
    corrections = []
    i_cap = max(0.0, p.i_limit_deg)
    for i, gains in enumerate(gain_rows):
        integral = None
        if state is not None:
            integral = state.integ_deg if p.cable_pi is None else state.cable_integ_deg[i]
        correction = [0.0, 0.0]
        for axis, error, enabled in ((ROLL, e_roll, roll_enabled), (PITCH, e_pitch, pitch_enabled)):
            if not enabled:
                continue
            kp, ki = gains[axis]
            correction[axis] = kp * error
            if integral is not None:
                if ki > 0.0:
                    proposed = integral[axis] + error * dt
                    cap = i_cap / ki
                    integral[axis] = clampf(proposed, -cap, cap)
                    if integral[axis] != proposed:
                        flags |= FLAG_I_CLAMPED
                elif p.cable_pi is not None:
                    integral[axis] = 0.0
                correction[axis] += ki * integral[axis] + p.kd * state.d_filt_deg_s[axis]
        corrections.append(correction)

    out = [0] * MOTOR_COUNT
    d2r = math.pi / 180.0
    ff_roll = roll_enabled and p.ff_axes[ROLL]
    ff_pitch = pitch_enabled and p.ff_axes[PITCH]
    k_ff_roll, k_ff_pitch = p.ff_axis_gains or (p.k_ff, p.k_ff)

    # 逐轴绳长差（给前馈用）

    # V4 几何把「整绳长」记在 `s_m[ROLL]`、`s_m[PITCH]` 恒为 0，
    # 所以 `s_m[PITCH]` 之差恒为 0 —— 分轴前馈会静默失效。
    # 正确做法：沿单轴走到目标、另一轴保持反馈处求一次值，取总长差。
    def _len_m(out_one, cable):
        return out_one.s_m[ROLL][cable] + out_one.s_m[PITCH][cable]

    _need_axis_probe = ff_roll or ff_pitch
    out_r_only = wrist_eval(t_r, fb_p) if (_need_axis_probe and ff_roll) else None
    out_p_only = wrist_eval(fb_r, t_p) if (_need_axis_probe and ff_pitch) else None
    for probe in (out_r_only, out_p_only):
        if probe is not None and not probe.math_valid:
            return None, flags | FLAG_GEOM_INVALID
    for i in range(MOTOR_COUNT):
        k_i = calib.k_counts_per_m[i]
        dth_r, dth_p = corrections[0 if p.cable_pi is None else i]
        if feedforward:
            dl = 0.0
            if ff_roll:
                dl += _len_m(out_r_only, i) - _len_m(out_ref, i)
            if ff_pitch:
                # roll 已到目标时再走 pitch，两段之和 = 总长差（对单段几何精确）
                dl += (
                    _len_m(out_p_only, i)
                    if out_r_only is None
                    else _len_m(out_t, i) - _len_m(out_r_only, i)
                )
            base = p.origin[i] + k_i * dl
            delta_c = 0.0
            if roll_enabled:
                delta_c += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                delta_c += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            value = base + delta_c
        elif p.max_step_roll > 0.0 or p.max_step_pitch > 0.0:
            dr = 0.0
            dp = 0.0
            if chord_from_fb:
                if ff_roll:
                    dr += k_ff_roll * k_i * (_len_m(out_r_only, i) - _len_m(out_fb, i))
                if ff_pitch:
                    _dlp = (
                        _len_m(out_p_only, i) - _len_m(out_fb, i)
                        if out_r_only is None
                        else _len_m(out_t, i) - _len_m(out_r_only, i)
                    )
                    dp += k_ff_pitch * k_i * _dlp
            if roll_enabled:
                dr += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                dp += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            if p.max_step_roll > 0.0:
                dr = clampf(dr, -p.max_step_roll, p.max_step_roll)
            if p.max_step_pitch > 0.0:
                dp = clampf(dp, -p.max_step_pitch, p.max_step_pitch)
            value = float(base_counts[i]) + dr + dp
        elif chord_from_fb:
            # 变体 C：每拍从当前位姿重算弦（不是从起环的 ref），
            # 基准同样是本拍实测。e=0 时 dl=0，输出就是实测（原地保持）。
            dl_r = (_len_m(out_r_only, i) - _len_m(out_fb, i)) if ff_roll else 0.0
            if ff_pitch:
                # 先把 roll 走到目标、再走 pitch：两段之和 == 总长差（精确）
                dl_p = (
                    _len_m(out_p_only, i) - _len_m(out_fb, i)
                    if out_r_only is None
                    else _len_m(out_t, i) - _len_m(out_r_only, i)
                )
            else:
                dl_p = 0.0
            if k_ff_roll == k_ff_pitch:
                ff_counts = k_ff_roll * k_i * (dl_r + dl_p)
            else:
                ff_counts = k_i * (k_ff_roll * dl_r + k_ff_pitch * dl_p)
            base = float(base_counts[i]) + ff_counts
            delta_c = 0.0
            if roll_enabled:
                delta_c += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                delta_c += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            value = base + delta_c
        else:
            base = float(base_counts[i])
            delta_c = 0.0
            if roll_enabled:
                delta_c += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                delta_c += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            value = base + delta_c
        if not math.isfinite(value):
            return None, flags | FLAG_NONFINITE
        out[i] = clampi(int(round(value)), p.origin[i] - p.soft_limit, p.origin[i] + p.soft_limit)
    return out, flags


def wrist_control_step_model(
    p: WristControlParams,
    calib: WristCalib,
    roll_deg: float,
    pitch_deg: float,
    roll_tgt_deg: float,
    pitch_tgt_deg: float,
    roll_enabled: bool = True,
    pitch_enabled: bool = True,
    ref_roll_deg: float | None = None,
    ref_pitch_deg: float | None = None,
) -> tuple:
    """保留旧的模型位置算法用于离线对照。在线位置模式使用 wrist_control_step_pid。"""
    return wrist_control_step_pid(
        p,
        calib,
        None,
        roll_deg,
        pitch_deg,
        roll_tgt_deg,
        pitch_tgt_deg,
        dt=0.0,
        feedforward=True,
        roll_enabled=roll_enabled,
        pitch_enabled=pitch_enabled,
        ref_roll_deg=ref_roll_deg,
        ref_pitch_deg=ref_pitch_deg,
    )


def wrist_control_step(
    p: WristControlParams,
    roll_deg: float,
    pitch_deg: float,
    roll_target_deg: float,
    pitch_target_deg: float,
) -> list:
    """一拍控制律：前馈 + 误差 P 校正 + 双重限幅。

    out[i] = origin[i]
           + gain_roll[i] * roll_tgt_clamped
           + gain_pitch[i] * pitch_tgt_clamped
           + kp * (gain_roll[i] * err_roll + gain_pitch[i] * err_pitch)
    误差先过死区；目标角先过 ±target_limit；输出钳到 origin±soft_limit。
    """
    lim = p.target_limit_deg
    r_tgt = clampf(roll_target_deg, -lim, lim)
    p_tgt = clampf(pitch_target_deg, -lim, lim)

    e_roll = r_tgt - roll_deg
    e_pitch = p_tgt - pitch_deg
    if -p.deadband_deg <= e_roll <= p.deadband_deg:
        e_roll = 0.0
    if -p.deadband_deg <= e_pitch <= p.deadband_deg:
        e_pitch = 0.0

    out = [0] * MOTOR_COUNT
    for i in range(MOTOR_COUNT):
        value = (
            p.origin[i]
            + p.gain_roll[i] * r_tgt
            + p.gain_pitch[i] * p_tgt
            + p.kp * (p.gain_roll[i] * e_roll + p.gain_pitch[i] * e_pitch)
        )
        out[i] = clampi(int(round(value)), p.origin[i] - p.soft_limit, p.origin[i] + p.soft_limit)
    return out

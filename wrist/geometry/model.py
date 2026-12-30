"""二轴腕部 V4 几何。输入角度为 rad，绳长和力臂为 m。

R = −∂L/∂q，力矩为 R @ f。兼容字段 s_m[ROLL] 存三绳总长，s_m[PITCH] 恒为零。
分轴前馈要分别求目标姿态的总长，不能把这两行当作两段独立绳长。
"""

from __future__ import annotations

import math

from wrist.geometry import wrist_r_v4 as _v4  # noqa: E402

ROLL = 0
PITCH = 1
N_CABLES = 3

RANGE_DEG = {ROLL: (-25.0, 25.0), PITCH: (-25.0, 45.0)}
LOW_PITCH_LIMIT_DEG = -24.0

# 仅浮点数值退化下限（与 H7 numerical_min_length_m 一致），不是工程安全门限。
NUMERICAL_MIN_LENGTH_M = 1e-8

# 与 H7 wrist_default_config 一致的数值阈值（数值语义，非工程判定）。
_RELATIVE_RANK_EPS = 1e-6
_POSITIVE_NULL_EPS = 1e-6


class WristModelOut:
    """V4 计算结果。区分数值有效、处于模型角度范围和低俯仰区域。"""

    __slots__ = ("r_m", "s_m", "math_valid", "low_pitch_zone", "angle_in_range")

    def __init__(self) -> None:
        self.r_m = [[0.0] * N_CABLES, [0.0] * N_CABLES]
        self.s_m = [[0.0] * N_CABLES, [0.0] * N_CABLES]
        self.math_valid = False
        self.low_pitch_zone = False
        self.angle_in_range = False


def _axis_in_range(axis: int, theta_rad: float) -> bool:
    lo, hi = RANGE_DEG[axis]
    return math.radians(lo) <= theta_rad <= math.radians(hi)


def wrist_eval(roll_rad: float, pitch_rad: float) -> WristModelOut:
    """用 V4 绳路模型求力臂矩阵与总绳长。输入 rad，输出 m。

    角度超范围仍可离线求值。调用方必须先检查 math_valid，再按用途处理 angle_in_range。
    """
    out = WristModelOut()
    valid = True
    try:
        st = _v4.evaluate_rad(roll_rad, pitch_rad)
    except (ValueError, TypeError):
        out.math_valid = False
        return out
    lengths_mm, r_m = st.lengths_mm, st.r_m
    for cable in range(N_CABLES):
        total = lengths_mm[cable] * 1e-3  # mm -> m
        out.s_m[ROLL][cable] = total  # 总长记在 ROLL 行（2.0 约定）
        out.s_m[PITCH][cable] = 0.0
        for axis in (ROLL, PITCH):
            out.r_m[axis][cable] = r_m[axis][cable]
            if not math.isfinite(out.r_m[axis][cable]):
                valid = False
        if (not math.isfinite(total)) or total <= NUMERICAL_MIN_LENGTH_M:
            valid = False
    out.math_valid = valid
    out.angle_in_range = _axis_in_range(ROLL, roll_rad) and _axis_in_range(PITCH, pitch_rad)
    out.low_pitch_zone = pitch_rad <= math.radians(LOW_PITCH_LIMIT_DEG)
    return out


def positive_null_direction(
    roll_rad: float, pitch_rad: float, out_model: "WristModelOut | None" = None
) -> tuple[float, float, float] | None:
    """单位右零空间方向（取向全正）；该姿态无全正内部预紧方向时返回 None。

    out_model：调用方已求过同一 (roll_rad, pitch_rad) 的 wrist_eval 结果时
    传入复用，省掉内部一次重复求值（张力守卫 100Hz 等高频路径用）；缺省
    行为与原版完全一致。

    与 H7 analyze_matrix 同口径：两行归一化叉积，秩阈/正分量阈 1e-6；
    存在 α≠0 使 α·n 全正当且仅当 n 全正或全负（允许统一翻转符号）。
    仅表示内部预紧方向存在，不表示任意张力/负载可实现。
    """
    out = out_model if out_model is not None else wrist_eval(roll_rad, pitch_rad)
    if not out.math_valid:
        return None
    a = out.r_m[ROLL]
    b = out.r_m[PITCH]
    na = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    nb = math.sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2])
    if na <= 0.0 or nb <= 0.0:
        return None
    a = [x / na for x in a]
    b = [x / nb for x in b]
    w = (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )
    nw = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    if (not math.isfinite(nw)) or nw <= _RELATIVE_RANK_EPS:
        return None
    n = (w[0] / nw, w[1] / nw, w[2] / nw)
    if all(x > _POSITIVE_NULL_EPS for x in n):
        return n
    if all(x < -_POSITIVE_NULL_EPS for x in n):
        return (-n[0], -n[1], -n[2])
    return None


FORCE_CLOSURE_ROLL_DEG = (-25.0, 25.0)
FORCE_CLOSURE_PITCH_DEG = (-25.0, 45.0)
FORCE_CLOSURE_ENVELOPE_ROLL_DEG = (-105.0, 85.0)
FORCE_CLOSURE_ENVELOPE_PITCH_DEG = (-40.0, 85.0)


def clamp_force_closure(roll_rad: float, pitch_rad: float) -> "tuple[float, float, bool]":
    """把 (roll, pitch) [rad] 钳进力封闭可行域。

    Returns:
        (钳后 roll_rad, 钳后 pitch_rad, 是否被钳过)

    NaN/Inf 退回区域中心（roll=0, pitch=0）并标记被钳。
    """
    lo_r = math.radians(FORCE_CLOSURE_ROLL_DEG[0])
    hi_r = math.radians(FORCE_CLOSURE_ROLL_DEG[1])
    lo_p = math.radians(FORCE_CLOSURE_PITCH_DEG[0])
    hi_p = math.radians(FORCE_CLOSURE_PITCH_DEG[1])
    if not (math.isfinite(roll_rad) and math.isfinite(pitch_rad)):
        return 0.0, 0.0, True
    r2 = min(max(roll_rad, lo_r), hi_r)
    p2 = min(max(pitch_rad, lo_p), hi_p)
    return r2, p2, (r2 != roll_rad or p2 != pitch_rad)

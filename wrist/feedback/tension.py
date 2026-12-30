"""三缆张力检查与力矩观测。先逐缆判过载，再检查整组反馈能否用于 R·f。
无全正零空间方向时预紧量不可用。停环和急停由运行层决定。
"""

from __future__ import annotations

import math

from wrist.control.force import F_SENSOR_MIN_N, STALE_MS
from wrist.geometry.model import PITCH, ROLL, positive_null_direction, wrist_eval

TENSION_OK = 0
TENSION_STALE = 1 << 0  # 样本过期/无效/几何无效：本拍不做安全判断
TENSION_SLACK = 1 << 1  # 任一缆低于 f_min（松绳，仅提示）
TENSION_OVERLOAD = 1 << 2  # 任一缆高于 f_max（过载，调用方应停闭环）


class TensionConfig:
    """守卫阈值。f_min/f_max 无默认值：必须实机给定（构造参数缺省/非法即抛错）。"""

    __slots__ = ("f_min_n", "f_max_n", "max_age_ms")

    def __init__(self, f_min_n: float = None, f_max_n: float = None, max_age_ms: float = STALE_MS):
        if f_min_n is None or f_max_n is None:
            raise ValueError("f_min_n / f_max_n 无默认值：必须由实机标定显式给定")
        if not (math.isfinite(f_min_n) and math.isfinite(f_max_n)):
            raise ValueError("f_min_n / f_max_n 必须为有限值")
        if f_min_n < 0.0 or f_max_n <= f_min_n:
            raise ValueError("需要 0 ≤ f_min_n < f_max_n")
        if not (math.isfinite(max_age_ms) and max_age_ms > 0.0):
            raise ValueError("max_age_ms 必须为正")
        self.f_min_n = float(f_min_n)
        self.f_max_n = float(f_max_n)
        self.max_age_ms = float(max_age_ms)


class TensionEval:
    """单次评估结果快照。STALE 时 τ/预紧为 NaN，有效通道仍检查过载。"""

    __slots__ = ("flags", "tau_roll_nm", "tau_pitch_nm", "preload_n", "slack", "overload")

    def __init__(self) -> None:
        self.flags = TENSION_STALE
        self.tau_roll_nm = math.nan
        self.tau_pitch_nm = math.nan
        self.preload_n = math.nan
        self.slack = [False, False, False]
        self.overload = [False, False, False]


def tension_evaluate(
    f_n, age_ms: float, cfg: TensionConfig, roll_rad: float, pitch_rad: float, *, geometry=None
) -> TensionEval:
    """评估一拍张力。geometry 可复用同一姿态已校验的 (模型输出, 全正预紧方向)。"""
    ev = TensionEval()
    if (
        not isinstance(f_n, (tuple, list))
        or len(f_n) != 3
        or not math.isfinite(age_ms)
        or not 0 <= age_ms <= cfg.max_age_ms
    ):
        return ev
    valid = [isinstance(v, (int, float)) and math.isfinite(v) for v in f_n]
    ev.overload = [ok and v > cfg.f_max_n for ok, v in zip(valid, f_n)]
    if any(ev.overload):
        ev.flags |= TENSION_OVERLOAD
    if (
        not all(valid)
        or min(f_n) < F_SENSOR_MIN_N
        or not math.isfinite(roll_rad)
        or not math.isfinite(pitch_rad)
    ):
        return ev
    out_model = geometry[0] if geometry is not None else wrist_eval(roll_rad, pitch_rad)
    if not out_model.math_valid:
        return ev
    f_n = [max(0.0, v) for v in f_n]
    ev.flags &= ~TENSION_STALE
    ev.tau_roll_nm = sum(out_model.r_m[ROLL][i] * f_n[i] for i in range(3))
    ev.tau_pitch_nm = sum(out_model.r_m[PITCH][i] * f_n[i] for i in range(3))

    n = (
        geometry[1]
        if geometry is not None
        else positive_null_direction(roll_rad, pitch_rad, out_model=out_model)
    )
    if n is not None:
        ev.preload_n = sum(f_n[i] * n[i] for i in range(3))

    for i in range(3):
        if f_n[i] < cfg.f_min_n:
            ev.slack[i] = True
    if any(ev.slack):
        ev.flags |= TENSION_SLACK
    return ev

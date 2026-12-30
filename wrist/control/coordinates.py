"""界面与模型坐标、手动点动增量和松紧绳方向。"""

from __future__ import annotations

from wrist.control.position import MODEL_AXIS_SIGN
from wrist.geometry.model import PITCH, RANGE_DEG
from wrist.settings import DIRECT_SIGN, PITCH_MODEL_SIGN, RELEASE_COUNTS


def direct_delta(motor: int, delta: int, signs=None) -> int:
    """直控增量按方向表换向（点动/手动相对目标用）。

    Args:
        signs: 方向表 {motor: ±1}；`None` → 用编译期 `DIRECT_SIGN`。
    """
    table = DIRECT_SIGN if signs is None else signs
    return int(round(float(delta) * float(table.get(int(motor), 1.0))))


def ui_to_model_torque(roll, pitch):
    return MODEL_AXIS_SIGN[0] * roll, MODEL_AXIS_SIGN[1] * pitch


def model_to_ui_torque(roll, pitch):
    # S 为对角正交矩阵，逆变换等于自身。
    return ui_to_model_torque(roll, pitch)


def pitch_model_deg(pitch_deg: float) -> float:
    """界面 pitch（用户看到/输入的角度）→ 模型 pitch（+X 右手定则）。"""
    return PITCH_MODEL_SIGN * pitch_deg


def pitch_ui_range() -> tuple:
    """界面 pitch 的可用范围（模型行程按 PITCH_MODEL_SIGN 镜像后的结果）。"""
    a = PITCH_MODEL_SIGN * RANGE_DEG[PITCH][0]
    b = PITCH_MODEL_SIGN * RANGE_DEG[PITCH][1]
    return (min(a, b), max(a, b))


def release_delta(trim_sign, counts=RELEASE_COUNTS):
    """按收绳方向反向放绳，返回三路计数增量。手动点动方向不得重复相乘。"""
    if (
        not isinstance(trim_sign, (list, tuple))
        or len(trim_sign) != 3
        or any(v not in (-1, 1) for v in trim_sign)
    ):
        return None
    return [-int(counts) * int(s) for s in trim_sign]


def tighten_t_use(t_tgt_raw, t_min_ui, t_max_ui, t_min_req, t_max_allow):
    """先按面板上下限裁剪预紧目标，再检查当前姿态可行区间。无解时返回拒绝原因。"""
    if t_min_ui > 0 and t_max_ui > 0 and t_max_ui <= t_min_ui:
        return None, f"tmin={t_min_ui:g} 必须 < tmax={t_max_ui:g}"
    t_use = float(t_tgt_raw)
    if t_min_ui > 0:
        t_use = max(t_use, t_min_ui)
    if t_max_ui > 0:
        t_use = min(t_use, t_max_ui)
    if t_use <= 0:
        return None, f"t_use={t_use:g} 必须 > 0"
    if t_use > 100:
        return None, "预紧上限 100N"
    if not (t_min_req <= t_use <= t_max_allow):
        return None, (
            f"t_use={t_use:g} 超出当前位姿可行域 "
            f"[{t_min_req:.2f},{t_max_allow:.2f}]（UI t 界与 f 盒冲突）"
        )
    return t_use, None

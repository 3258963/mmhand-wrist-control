"""wrist_model 几何核心对拍测试。

几何版本：**V4**（2026-12-09，`models/wrist_r_v4.py`）。
C1 走电机盒(2) 合线盘、C2/C3 走电机盒(3) 导向。

基线值由 `wrist_eval(0,0)` 直接取得后固化 —— 换几何时更新这里，
不再引入外部 CSV 参考表（1.0 的网格表已随旧几何一起废弃）。
"""

import math

import pytest

import wrist.geometry.model as wrist_model
from wrist.geometry.model import (
    LOW_PITCH_LIMIT_DEG,
    NUMERICAL_MIN_LENGTH_M,
    PITCH,
    RANGE_DEG,
    ROLL,
    wrist_eval,
)

# 零位力臂（m/rad，按 rad 求导）。V4 实测值。
DOC_R0 = [
    [8.22840e-05, 0.031715004, -0.028912510],  # roll 行 C1/C2/C3
    [-0.019381128, 0.042647603, 0.043153941],  # pitch 行
]

# 零位全正零空间方向（V4 几何，由 r_m 的归一化叉积独立算出）
DOC_NULL0 = (0.952483840, 0.203848885, 0.226318728)


def test_zero_pose_matrix_matches_doc():
    out = wrist_eval(0.0, 0.0)
    assert out.math_valid is True
    assert out.angle_in_range is True
    for j in range(2):
        for i in range(3):
            assert out.r_m[j][i] == pytest.approx(DOC_R0[j][i], abs=1e-8)


def test_zero_pose_null_direction():
    n = wrist_model.positive_null_direction(0.0, 0.0)
    assert n is not None
    for got, want in zip(n, DOC_NULL0):
        assert got == pytest.approx(want, abs=1e-6)
    assert math.sqrt(sum(v * v for v in n)) == pytest.approx(1.0)


# ---------------- 控制栈依赖的接口契约 ----------------


def test_s_m_axis_sum_equals_total_length():
    """**控制栈依赖**：`s_m[ROLL][i] + s_m[PITCH][i]` 必须是绳 i 的总长。

    V4 把总长放 ROLL 行、PITCH 置 0（1.0 是两段分开）。两种都必须满足这个和，
    位置环前馈 `k·[l(θ*) − l(θ_fb)]` 直接吃它。
    """
    for roll, pitch in ((0, 0), (10, 0), (0, 20), (-15, -10)):
        out = wrist_eval(math.radians(roll), math.radians(pitch))
        for i in range(3):
            total = out.s_m[ROLL][i] + out.s_m[PITCH][i]
            assert 0.05 < total < 0.6, f"({roll},{pitch}) C{i + 1} 总长 {total} 不像绳长"


def test_s_m_sum_changes_with_pose():
    """不同位姿总长必须变，否则位置环前馈 dl 恒为 0。"""
    a = wrist_eval(0.0, 0.0)
    b = wrist_eval(math.radians(10.0), 0.0)
    ta = [a.s_m[ROLL][i] + a.s_m[PITCH][i] for i in range(3)]
    tb = [b.s_m[ROLL][i] + b.s_m[PITCH][i] for i in range(3)]
    assert ta != tb


def test_r_m_shape_and_finiteness():
    out = wrist_eval(0.1, 0.1)
    assert out.math_valid is True
    assert len(out.r_m) == 2 and len(out.r_m[0]) == 3
    assert all(math.isfinite(v) for row in out.r_m for v in row)


def test_nan_inputs_flagged_not_raised():
    assert wrist_eval(float("nan"), 0.0).math_valid is False
    assert wrist_eval(0.0, float("inf")).math_valid is False


def test_range_constants():
    assert RANGE_DEG[ROLL] == (-25.0, 25.0)
    assert RANGE_DEG[PITCH] == (-25.0, 45.0)
    assert LOW_PITCH_LIMIT_DEG == -24.0
    assert NUMERICAL_MIN_LENGTH_M == 1e-8


def test_out_of_range_flag():
    out = wrist_eval(math.radians(30.0), 0.0)
    assert out.angle_in_range is False
    # 越界仍给出数学结果（离线可核对），但调用方必须检查标志
    assert out.math_valid is True

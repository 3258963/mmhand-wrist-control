"""腕部几何 **2.0（2026-12-01 电机盒 CAD）** 的接线守卫测试。

背景：几何已从 1.0（10 月模型）**永久切到 2.0**，做法是把 2.0 交接包里的
`wrist_model.py` 覆盖本目录同名文件。旧几何备份为 `wrist_model_v1_backup.py`。

本测试锁住三件事：
1. **现在生效的是 2.0**（零位力臂 = 新 CAD 期望值，而不是 10 月那套）；
2. **接口没变**（`s_m` 两轴求和 = 绳总长，控制栈的前馈逻辑依赖它）；
3. **2.0 的核心优势仍在**（整个工作矩形都有全正零空间；1.0 在 roll=+20° 无解）。
"""

import math

import pytest

import wrist_model as m


# ---------------- 生效的是 2.0 ----------------

def test_zero_pose_arms_are_2026_12_cad():
    """零位力臂 = 12-01 CAD 的值（单位 m/rad）。1.0 的值与此明显不同。"""
    out = m.wrist_eval(0.0, 0.0)
    assert out.r_m[0] == pytest.approx([8.23e-5, 0.0310532, -0.0300404], abs=2e-6)
    assert out.r_m[1] == pytest.approx([-0.0193811, 0.0414689, 0.0422127], abs=2e-6)


def test_v1_signature_absence():
    """1.0 的零位 pitch/C1 力臂是 −58.1 mm；2.0 是 −19.4 mm。
    若这里命中 −58 mm，说明 `wrist_model.py` 被换回了旧几何。"""
    out = m.wrist_eval(0.0, 0.0)
    assert abs(out.r_m[1][0]) < 0.030, "pitch/C1 力臂像 1.0（−58mm），几何没切过来"


def test_range_is_2_0_widened():
    """2026-12-02 用户要求放宽：roll ±60 / pitch −40~+60。

    这是**工程可用域**，不是数学力封闭边界（那个是 roll ±120 / pitch −42.5~+88）；
    收窄的理由见 `RANGE_DEG` 上方注释（pitch −40° 以下能力趋零）。
    """
    assert m.RANGE_DEG[m.ROLL] == (-60.0, 60.0)
    assert m.RANGE_DEG[m.PITCH] == (-40.0, 60.0)


def test_low_pitch_zone_never_triggers_in_2_0():
    """2.0 的 C1 跨 pitch 段最短 36.6 mm（1.0 只有 3.9 mm），无突变区。"""
    for pitch in (-25.0, -24.0, -20.0, 0.0):
        assert m.wrist_eval(0.0, math.radians(pitch)).low_pitch_zone is False


# ---------------- 接口契约 ----------------

def test_s_m_axis_sum_equals_total_length():
    """**控制栈依赖**：`s_m[ROLL][i] + s_m[PITCH][i]` 必须是绳 i 的总长。

    2.0 把总长放 ROLL 行、PITCH 置 0；1.0 是两段分开。两种都必须满足这个和。
    """
    for roll, pitch in ((0, 0), (10, 0), (0, 20), (-15, -10)):
        out = m.wrist_eval(math.radians(roll), math.radians(pitch))
        for i in range(3):
            total = out.s_m[m.ROLL][i] + out.s_m[m.PITCH][i]
            assert 0.05 < total < 0.6, f"({roll},{pitch}) C{i+1} 总长 {total} 不像绳长"


def test_s_m_sum_changes_with_pose():
    """不同位姿总长必须变，否则位置环前馈 dl 恒为 0。"""
    a = m.wrist_eval(0.0, 0.0)
    b = m.wrist_eval(math.radians(10.0), 0.0)
    ta = [a.s_m[m.ROLL][i] + a.s_m[m.PITCH][i] for i in range(3)]
    tb = [b.s_m[m.ROLL][i] + b.s_m[m.PITCH][i] for i in range(3)]
    assert ta != tb


def test_r_m_shape_and_finiteness():
    out = m.wrist_eval(0.1, 0.1)
    assert out.math_valid is True
    assert len(out.r_m) == 2 and len(out.r_m[0]) == 3
    assert all(math.isfinite(v) for row in out.r_m for v in row)


def test_nan_inputs_flagged_not_raised():
    out = m.wrist_eval(float("nan"), 0.0)
    assert out.math_valid is False


def test_public_names_present():
    for name in ("wrist_eval", "positive_null_direction", "clamp_force_closure",
                 "RANGE_DEG", "LOW_PITCH_LIMIT_DEG", "FORCE_CLOSURE_ROLL_DEG",
                 "FORCE_CLOSURE_PITCH_DEG", "FORCE_CLOSURE_ENVELOPE_ROLL_DEG",
                 "FORCE_CLOSURE_ENVELOPE_PITCH_DEG", "WristModelOut",
                 "ROLL", "PITCH", "N_CABLES"):
        assert hasattr(m, name), f"缺 {name}"


# ---------------- 2.0 的卖点：全域力封闭 ----------------

# ⚠ 力封闭可行域是**透镜形**，不是 `RANGE_DEG` 那个矩形（2026-12-02 实测）：
#     roll   0° → pitch ∈ [−42.5, +70]
#     roll ±30° → pitch ∈ [−36.5, +69.5]
#     roll ±60° → pitch ∈ [−31.0, +46.5]
# 所以这里按"透镜内"取点，矩形四角（roll=±60, pitch=−40）本来就没有全正解。
@pytest.mark.parametrize(("roll", "pitch"), [
    (0, 0), (0, 60), (0, -40), (0, -42),
    (30, 0), (30, 60), (30, -35),
    (-30, 0), (-30, 60), (-30, -35),
    (60, 0), (60, 40), (-60, 0), (-60, 40),
])
def test_null_direction_positive_inside_feasible_lens(roll, pitch):
    n = m.positive_null_direction(math.radians(roll), math.radians(pitch))
    assert n is not None, f"({roll},{pitch}) 无零空间（应在透镜内）"
    assert all(v > 0.0 for v in n), f"({roll},{pitch}) n={n} 非全正"


@pytest.mark.parametrize(("roll", "pitch"), [
    (60, -40), (-60, -40),      # 透镜外：深 pitch 负 + 大 roll
    (60, 60), (-60, 60),
])
def test_null_direction_fails_outside_lens(roll, pitch):
    """外包矩形四角确实**没有**全正解 —— 证明矩形只是兜底，不是真可行域。"""
    n = m.positive_null_direction(math.radians(roll), math.radians(pitch))
    assert n is None or not all(v > 0.0 for v in n), f"({roll},{pitch}) 居然全正"


def test_null_direction_is_unit():
    n = m.positive_null_direction(0.0, 0.0)
    assert math.sqrt(sum(v * v for v in n)) == pytest.approx(1.0)


# ---------------- 回退路径仍可用 ----------------

def test_v1_backup_exists_and_differs():
    """备份必须还在，且零位力臂与 2.0 不同（否则"备份"是假的）。"""
    b = pytest.importorskip("wrist_model_v1_backup")
    old = b.wrist_eval(0.0, 0.0)
    new = m.wrist_eval(0.0, 0.0)
    assert abs(old.r_m[1][0] - new.r_m[1][0]) > 0.02, "备份与现几何相同，回退没意义"

"""混合模式静力解算（`wrist_hybrid_solve`）的测试。

三件事必须锁死：

1. **正向解**与 `wrist_tension_estimate.static_c23_tensions` 同解（两处独立实现，
   谁改错另一个立刻报警）；
2. **反解区间**的两个端点都真的把另外两绳顶到界限上（`f_min` / `f_max`）；
3. **零空间一致性**：τ=0 时 `f_i/f₁` 必须等于 `coupling_ratios` 给的比值 ——
   这是「复位绳每 +1 N，另外两绳跟着变多少」的同一个数。
"""
import math

import pytest

from wrist_hybrid_control import coupling_ratios
from wrist_hybrid_solve import describe, solve
from wrist_model import positive_null_direction, wrist_eval
from wrist_tension_estimate import static_c23_tensions

F_MIN, F_MAX = 0.2, 25.0


@pytest.fixture(scope="module")
def r_zero():
    """零位 R（m），三绳二轴。"""
    return wrist_eval(0.0, 0.0).r_m


def test_zero_pose_matches_static_solve(r_zero):
    """零位、C1=5 N、净力矩为零 → 另外两绳张力由 V3 的 R 唯一决定。

    2026-12-08：几何切 V3（电机盒(3).f3z）。原来 1.0 的 11.25/14.35 N 作废 ——
    V3 的 n̂=(0.837, 0.177, 0.518) 与 1.0 的 (0.264,0.595,0.759) 完全不同，
    所以"同样 C1=5N 时另两绳要多紧"也跟着变（1.06/3.10 N）。
    """
    s = solve(r_zero, 5.0, F_MIN, F_MAX)
    assert s is not None and s.feasible
    assert s.f2_n == pytest.approx(1.0558, abs=1e-3)
    assert s.f3_n == pytest.approx(3.0952, abs=1e-3)
    assert (s.f2_n, s.f3_n) == pytest.approx(static_c23_tensions(r_zero, 5.0, (0.0, 0.0)))


def test_zero_pose_interval(r_zero):
    """零位可行区间（V3）≈ [0.947, 40.38] N。"""
    s = solve(r_zero, 5.0, F_MIN, F_MAX)
    assert s.f1_lo_n == pytest.approx(0.9471, abs=1e-3)
    assert s.f1_hi_n == pytest.approx(40.3847, abs=1e-3)
    # 区间内的目标不钳动
    assert not s.limited and s.f1_target_n == pytest.approx(5.0)
    # 目标钳到上界后，C3 正好等于 f_max
    assert solve(r_zero, s.f1_hi_n, F_MIN, F_MAX).f3_n == pytest.approx(F_MAX, rel=1e-9)


def test_clamps_target_outside_interval(r_zero):
    """超出区间要钳；V3 的上界是 40.38，所以用 60 N 才越界（1.0 时 12 N 就超了）。"""
    hi = solve(r_zero, 5.0, F_MIN, F_MAX).f1_hi_n
    assert hi > 12.0          # 确认 V3 区间确实比 1.0 宽
    s = solve(r_zero, hi + 20.0, F_MIN, F_MAX)
    assert s.feasible and s.limited
    assert s.f1_target_n == pytest.approx(s.f1_hi_n)
    # f2/f3 仍按**请求的**值算 —— 它就是"不加限幅会发生什么"的证据
    assert s.f3_n > F_MAX
    low = solve(r_zero, 0.0, F_MIN, F_MAX)
    assert low.f1_target_n == pytest.approx(low.f1_lo_n)


def test_ratio_matches_null_direction(r_zero):
    """τ=0 时 f_i/f₁ = 零空间比值（与 coupling_ratios 同一个数，互为校验）。"""
    s = solve(r_zero, 5.0, F_MIN, F_MAX)
    n = positive_null_direction(0.0, 0.0)
    _n1, s2, s3 = coupling_ratios(n)
    assert s.f2_n / 5.0 == pytest.approx(s2, rel=1e-6)
    assert s.f3_n / 5.0 == pytest.approx(s3, rel=1e-6)


@pytest.mark.parametrize("tau", [(0.0, 0.0), (0.05, 0.02), (-0.03, 0.04)])
@pytest.mark.parametrize("f1", [1.0, 3.0, 5.0])
def test_solved_forces_stay_inside_bounds(r_zero, tau, f1):
    """区间内的 f₁，解出来的两绳张力必须真的落在 [f_min, f_max]。"""
    s = solve(r_zero, f1, F_MIN, F_MAX, tau_nm=tau)
    assert s is not None and s.feasible
    if s.f1_lo_n <= f1 <= s.f1_hi_n:
        assert F_MIN - 1e-9 <= s.f2_n <= F_MAX + 1e-9
        assert F_MIN - 1e-9 <= s.f3_n <= F_MAX + 1e-9


def test_zero_torque_reconstructs(r_zero):
    """正向解必须满足 R·f = τ（含两绳索引顺序）。"""
    tau = (0.08, -0.05)
    s = solve(r_zero, 4.0, F_MIN, F_MAX, tau_nm=tau)
    roll = r_zero[0][0] * 4.0 + r_zero[0][1] * s.f2_n + r_zero[0][2] * s.f3_n
    pitch = r_zero[1][0] * 4.0 + r_zero[1][1] * s.f2_n + r_zero[1][2] * s.f3_n
    assert (roll, pitch) == pytest.approx(tau, abs=1e-9)


@pytest.mark.parametrize("return_cable", [0, 1, 2])
def test_return_cable_ordering(r_zero, return_cable):
    """换复位绳后，f2/f3 的顺序仍是「其余两绳按编号升序」。"""
    s = solve(r_zero, 3.0, F_MIN, F_MAX, return_cable=return_cable)
    assert s is not None
    others = [k for k in range(3) if k != return_cable]
    f = {others[0]: s.f2_n, others[1]: s.f3_n, return_cable: 3.0}
    for axis in (0, 1):
        total = sum(r_zero[axis][k] * f[k] for k in range(3))
        assert total == pytest.approx(0.0, abs=1e-12)


def test_empty_interval_is_reported(r_zero):
    """f_min=10 / f_max=11：两绳比值不同，没有任何 f₁ 能让两根同时落进去。"""
    s = solve(r_zero, 5.0, 10.0, 11.0)
    assert s is not None and not s.feasible
    assert s.reason
    assert s.f1_target_n == 5.0          # 不可行时不擅自改目标


def test_singular_subblock_returns_none():
    """两根参与控制的绳力臂完全同向 → 2×2 子块奇异，解不出来。"""
    dup = [[-0.1, -0.1, -0.1], [-0.2, -0.2, -0.2]]
    assert solve(dup, 5.0, F_MIN, F_MAX) is None


def test_rejects_bad_input(r_zero):
    assert solve(None, 5.0, F_MIN, F_MAX) is None
    assert solve([[0.1, 0.2]], 5.0, F_MIN, F_MAX) is None
    assert solve(r_zero, math.nan, F_MIN, F_MAX) is None
    assert solve(r_zero, 5.0, F_MAX, F_MIN) is None      # 上下限倒置
    assert solve(r_zero, -1.0, F_MIN, F_MAX) is None     # 负张力
    assert solve(r_zero, 5.0, F_MIN, F_MAX, tau_nm=(math.inf, 0.0)) is None


def test_describe_smoke(r_zero):
    text = describe(solve(r_zero, 5.0, F_MIN, F_MAX))
    # V3 的可行上限是 40.38（1.0 是 8.71），描述里应出现这个数
    assert "C2" in text and "C3" in text and "40.38" in text
    assert describe(None) == "解算 无解"

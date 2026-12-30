"""绳长前馈（`wrist_force_law.length_ff_counts` + `wrist_force_v2_step` 接线）。

锁住的不变量：
  1. 前馈在**电机 counts 域**，等于 `k·ΔL`，与 trim_sign 无关（不能只乘 ±1）
  2. `ff_length_ref=None` 或 `ff_gain=0` ⟹ 输出与旧版逐位一致（全 0）
  3. 前馈**不经过 max_step**（几何量必须走到，不能被张力环限幅截断）
  4. 非有限/长度不符的输入退化为 0，绝不停环（它只是加速项）
"""

import math

import pytest

import wrist.geometry.model as wm
from wrist.control.force import (
    IncrPiState,
    WristForceV2Params,
    length_ff_counts,
    wrist_force_v2_step,
)

D2R = math.pi / 180.0
# 与 run_data/scope_exports/wrist_calib.json 一致（C1 正、C2 正、C3 负）
K = [108649.77, 118527.03, -118527.03]
TRIM_SIGN = [-1 if v > 0 else 1 for v in K]


def _length(pitch_deg, roll_deg=0.0):
    """三缆总绳长 [m] —— V4 把总长记在 s_m[ROLL]，s_m[PITCH] 恒 0。"""
    o = wm.wrist_eval(roll_deg * D2R, pitch_deg * D2R)
    return [o.s_m[0][i] + o.s_m[1][i] for i in range(3)]


def _params(**kw):
    o = wm.wrist_eval(0.0, 0.0)
    args = dict(
        tau_d=(0.0, 0.0),
        preload_n=3.0,
        kp=0.0,
        ki=0.0,
        trim_sign=TRIM_SIGN,
        max_trim=8000.0,
        f_max=50.0,
        f_min=0.3,
        deadband=0.01,
        r_m=o.r_m,
        null_dir=wm.positive_null_direction(0.0, 0.0, out_model=o),
        max_step=500.0,
        kp_inner=15.0,
        ki_inner=18.0,
        i_term_lim=30.0,
        k_ff=K,
    )
    args.update(kw)
    return WristForceV2Params(**args)


def _flat_solver(r_m, null_dir, tr, tp, tfl, fmin, fmax):
    """张力目标恒为 2 N —— 误差为 0，测到的 trim 只剩前馈。"""
    return [2.0, 2.0, 2.0], 0, 1.0


def test_pitch_10deg_matches_k_times_dL():
    """pitch 0→10°：前馈 = k·ΔL，逐缆等于几何算出来的电机增量。"""
    l0, l10 = _length(0.0), _length(10.0)
    ff = length_ff_counts(K, l10, l0, gain=1.0)
    expect = [K[i] * (l10[i] - l0[i]) for i in range(3)]
    assert ff == pytest.approx(expect, abs=1e-9)
    # 实机量级：C1 +385 / C2 −918 / C3 +930 counts（10° pitch）
    assert ff[0] == pytest.approx(384.67, abs=0.5)
    assert ff[1] == pytest.approx(-917.85, abs=0.5)
    assert ff[2] == pytest.approx(929.78, abs=0.5)


def test_ff_lands_in_trim_without_sign_extra():
    """误差为 0 时 trim 就是前馈本身 —— 证明没有多乘/少乘一个 trim_sign。"""
    l0, l10 = _length(0.0), _length(10.0)
    trim, flags, _ = wrist_force_v2_step(
        _params(ff_length=l10, ff_length_ref=l0),
        IncrPiState(),
        [2.0, 2.0, 2.0],
        5.0,
        0.01,
        _flat_solver,
    )
    expect = [K[i] * (l10[i] - l0[i]) for i in range(3)]
    assert flags == 0
    assert trim == pytest.approx(expect, abs=0.02)


def test_ff_off_is_bit_identical_to_old_behaviour():
    """参考为 None / 系数为 0 ⟹ 全 0，旧调用点行为不变。"""
    l0, l10 = _length(0.0), _length(10.0)
    for kw in (
        {},
        {"ff_length": l10, "ff_length_ref": None},
        {"ff_length": l10, "ff_length_ref": l0, "ff_gain": 0.0},
    ):
        trim, _, _ = wrist_force_v2_step(
            _params(**kw), IncrPiState(), [2.0, 2.0, 2.0], 5.0, 0.01, _flat_solver
        )
        assert trim == [0.0, 0.0, 0.0], kw


def test_ff_gain_scales_linearly():
    """系数 0.5 就是全额的一半（模型可信度不高时的稳妥档）。"""
    l0, l10 = _length(0.0), _length(10.0)
    full = length_ff_counts(K, l10, l0, gain=1.0)
    half = length_ff_counts(K, l10, l0, gain=0.5)
    assert half == pytest.approx([v * 0.5 for v in full], abs=1e-9)


def test_ff_is_not_truncated_by_max_step():
    """max_step=20 时 PI 被夹住，但前馈照走 —— 否则绳长永远对不上。"""
    l0, l10 = _length(0.0), _length(10.0)
    trim, _, _ = wrist_force_v2_step(
        _params(ff_length=l10, ff_length_ref=l0, max_step=20.0),
        IncrPiState(),
        [2.0, 2.0, 2.0],
        5.0,
        0.01,
        _flat_solver,
    )
    expect = [K[i] * (l10[i] - l0[i]) for i in range(3)]
    assert trim == pytest.approx(expect, abs=0.02)
    assert abs(trim[1]) > 20.0


def test_ff_degrades_to_zero_on_bad_input():
    """长度缺项/非有限/参考缺失 → 全 0（退化为无前馈，不停环）。"""
    assert length_ff_counts(K, [0.1, 0.1], [0.0, 0.0, 0.0]) == [0.0, 0.0, 0.0]
    assert length_ff_counts(K, [0.1, math.nan, 0.1], [0.0, 0.0, 0.0]) == [0.0, 0.0, 0.0]
    assert length_ff_counts(K, [0.1, 0.1, 0.1], None) == [0.0, 0.0, 0.0]
    assert length_ff_counts(None, [0.1, 0.1, 0.1], [0.0, 0.0, 0.0]) == [0.0, 0.0, 0.0]


def test_ff_follows_hardware_k_sign():
    """k 整体换号（换电机方向）时前馈跟着翻 —— 与位置环的 J 同一个约定。"""
    l0, l10 = _length(0.0), _length(10.0)
    pos = length_ff_counts(K, l10, l0)
    neg = length_ff_counts([-v for v in K], l10, l0)
    assert pos == pytest.approx([-v for v in neg], abs=1e-9)

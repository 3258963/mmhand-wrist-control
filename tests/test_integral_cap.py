"""张力积分上限与方向相关的抗饱和。"""

import pytest

from wrist.control.force import (
    TENSION_I_TERM_LIM_COUNTS,
    WristForceV2Params,
    WristTensionParams,
    WristTightParams,
    _incr_step,
)

KP, KI, DT = 10.0, 20.0, 0.01
MS = 340.0


def _run(e, lim, ticks=300, ms=MS, integ=0.0, resid=0.0):
    for _ in range(ticks):
        integ, resid, step = _incr_step(e, integ, resid, KP, KI, DT, ms, lim)
    return integ, step


# ---------------- 基元行为 ----------------


@pytest.mark.parametrize("sign", [-1, 1])
def test_saturation_only_allows_unwinding(sign):
    integ, _, step = _incr_step(sign * 50, 0.0, 0.0, KP, KI, DT, 20.0, 5.0)
    assert integ == 0 and step == sign * 20
    integ, _, step = _incr_step(-sign, 0.0, 0.0, KP, KI, DT, 20.0, 5.0, ff_term=sign * 50)
    assert integ == pytest.approx(-sign * DT) and step == sign * 20


def test_integral_cap_when_unsaturated():
    """不同上限 → 积分停在不同位置；且贡献不超过上限。"""
    for lim in (5.0, 20.0, 50.0):
        integ, _ = _run(5.0, lim)
        assert KI * integ == pytest.approx(lim)
        assert KI * integ <= lim + 1e-9


def test_zero_cap_disables_integral():
    """上限 0 → 纯 P：状态恒 0，步长只由 kp·e 决定。"""
    integ, step = _run(5.0, 0.0)
    assert integ == 0.0
    assert step == int(round(KP * 5.0))


def test_step_limit_blocks_growth_at_and_above_saturation():
    results = []
    for ms in (20.0, 50.0, 340.0):
        integ, _ = _run(5.0, 5.0, ms=ms)
        results.append(round(KI * integ, 6))
    assert results == [0.0, 0.0, 5.0]


def test_unwinds_after_error_reverses():
    """接触后误差转负，积分要能反向退（不是只朝一个方向顶）。"""
    integ, _ = _run(5.0, 5.0)
    assert KI * integ == pytest.approx(5.0)
    for _ in range(100):
        integ, _resid, _step = _incr_step(-1.0, integ, 0.0, KP, KI, DT, MS, 5.0)
    assert KI * integ == pytest.approx(-5.0)


def test_unsaturated_integrates_both_small_and_large_errors():
    small, _r1, _s1 = _incr_step(0.1, 0.0, 0.0, KP, KI, DT, 340.0, 5.0)
    big, _r2, _s2 = _incr_step(5.0, 0.0, 0.0, KP, KI, DT, 340.0, 5.0)
    assert small == pytest.approx(0.1 * DT)
    assert big == pytest.approx(5.0 * DT)


# ---------------- 参数类 ----------------


def test_three_modes_accept_zero_cap():
    """填 0 不能再抛 ValueError（原来的校验要求 > 0）。"""
    common = dict(
        kp=KP,
        ki=KI,
        trim_sign=(1, 1, 1),
        max_trim=5000.0,
        max_step=MS,
        f_max=25.0,
        deadband=0.05,
        i_term_lim=0.0,
    )
    t = WristTensionParams(f_target=(5.0, 5.0, 5.0), **common)
    assert t.i_term_lim == 0.0
    g = WristTightParams(t_target=15.0, null_dir=(0, 1, 0), **common)
    assert g.i_term_lim == 0.0
    v = WristForceV2Params(
        tau_d=(0.0, 0.0),
        preload_n=5.0,
        kp=0.0,
        ki=0.0,
        f_min=0.2,
        r_m=(1, 0, 0),
        null_dir=(0, 1, 0),
        kp_inner=KP,
        ki_inner=KI,
        **{k: x for k, x in common.items() if k not in ("kp", "ki")},
    )
    assert v.i_term_lim == 0.0


def test_default_cap_matches_module_constant():
    """不显式传时使用模块常量（当前 5 counts）。"""
    p = WristTensionParams(
        f_target=(5.0, 5.0, 5.0),
        kp=KP,
        ki=KI,
        trim_sign=(1, 1, 1),
        max_trim=5000.0,
        max_step=MS,
        f_max=25.0,
        deadband=0.05,
    )
    assert p.i_term_lim == pytest.approx(TENSION_I_TERM_LIM_COUNTS)


def test_negative_cap_still_rejected():
    with pytest.raises(ValueError):
        WristTensionParams(
            f_target=(5.0, 5.0, 5.0),
            kp=KP,
            ki=KI,
            trim_sign=(1, 1, 1),
            max_trim=5000.0,
            max_step=MS,
            f_max=25.0,
            deadband=0.05,
            i_term_lim=-1.0,
        )

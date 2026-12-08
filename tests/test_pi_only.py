"""张力环**纯 PI**（D 已删除）—— 2026-11-27 用户定案。

背景：张力信号噪声被微分会放大成舵机抖动，现场"干扰太大"，所以三个力控模式
（张力 / 力矩 / 张紧）统一回到纯 PI：

    u = Kp·e + Ki·∫e

本文件锁住三件事：
1. `_incr_step` / `wrist_tension_cable_step` 的签名里**没有 D 相关参数**；
2. 参数类**没有** `kd / kd3` 字段（传进去也不起作用）；
3. 纯 PI 的行为：阶跃下按 `Kp·e` 出步长、`Ki` 累积补静差、`i_term_lim` 封顶。
"""

import inspect

import pytest

import wrist_force_law as w


def _params(**kw):
    base = dict(f_target=(2.0, 2.0, 2.0), kp=15.0, ki=0.0, trim_sign=(1, 1, 1),
                max_trim=3000.0, f_max=30.0, deadband=0.0, max_step=200.0,
                i_term_lim=10.0)
    base.update(kw)
    return w.WristTensionParams(**base)


# ---------------- 结构：D 真的没了 ----------------

def test_incr_step_has_no_derivative_argument():
    names = list(inspect.signature(w._incr_step).parameters)
    assert names == ["e_i", "integ_i", "resid_i", "kp", "ki", "dt",
                     "max_step", "i_term_lim"], names


def test_cable_step_has_no_derivative_argument():
    names = set(inspect.signature(w.wrist_tension_cable_step).parameters)
    allowed = {"state", "cable", "error_n", "kp", "ki", "dt", "max_step",
               "i_term_lim", "deadband"}
    assert names == allowed, names


def test_params_class_has_no_kd_field():
    p = _params()
    assert not hasattr(p, "kd") and not hasattr(p, "kd3")


def test_derivative_primitive_is_gone():
    assert not hasattr(w, "tension_d_err_counts")
    assert not hasattr(w, "tension_d_counts")
    assert not hasattr(w, "D_TERM_MAX_FRAC")


def test_state_has_no_derivative_slots():
    st = w.WristTensionState()
    assert not hasattr(st, "e_prev") and not hasattr(st, "d_filt")


# ---------------- 行为：纯 PI ----------------

def test_step_equals_kp_times_error():
    """首拍：Ki=0、无残差 → step = round(kp·e)。"""
    p = _params(kp=15.0)
    trim, _fl = w.wrist_tension_step(p, w.WristTensionState(),
                                     [1.0, 1.0, 1.0], 0.0, 0.01)
    assert trim[0] == pytest.approx(15.0 * 1.0, abs=1)


def test_saturation_at_max_step():
    p = _params(kp=100.0, max_step=80.0)
    trim, _fl = w.wrist_tension_step(p, w.WristTensionState(),
                                     [0.0, 0.0, 0.0], 0.0, 0.01)
    assert trim[0] == pytest.approx(80.0, abs=1)


def test_integral_accumulates_and_caps():
    """Ki>0：误差恒定时积分持续累积，但贡献封顶在 i_term_lim。"""
    p = _params(kp=0.0, ki=20.0, i_term_lim=5.0, max_step=1000.0)
    st = w.WristTensionState()
    steps = []
    for _ in range(200):
        trim, _fl = w.wrist_tension_step(p, st, [0.0, 0.0, 0.0], 0.0, 0.01)
        steps.append(trim[0])
    assert steps[0] < steps[5] < steps[50]          # 单调增长
    assert max(steps) <= 5.0 + 1.0                   # 封顶在 i_term_lim


def test_deadband_zeroes_small_error():
    p = _params(kp=15.0, deadband=0.05)
    trim, _fl = w.wrist_tension_step(p, w.WristTensionState(),
                                     [1.99, 1.99, 1.99], 0.0, 0.01)
    assert trim == [0.0, 0.0, 0.0]


def test_per_cable_gains_still_work():
    """逐缆 kp3/ki3 仍然生效（D 删了不影响这个）。"""
    p = _params(kp=15.0, kp3=[10.0, 20.0, 30.0])
    trim, _fl = w.wrist_tension_step(p, w.WristTensionState(),
                                     [0.0, 0.0, 0.0], 0.0, 0.01)
    # 误差 = 2 N（目标 2、实测 0）⟹ 步长 = kp_i × 2
    assert trim[0] == pytest.approx(20.0, abs=1)     # 10 × 2
    assert trim[1] == pytest.approx(40.0, abs=1)     # 20 × 2
    assert trim[2] == pytest.approx(60.0, abs=1)     # 30 × 2


def test_stale_still_gates_on_age():
    """样本过期仍然冻结（与 D 无关的安全行为）。"""
    p = _params()
    trim, fl = w.wrist_tension_step(p, w.WristTensionState(),
                                    [2.0, 2.0, 2.0], w.STALE_MS + 50.0, 0.01)
    assert trim is None and fl == w.FORCE_STALE

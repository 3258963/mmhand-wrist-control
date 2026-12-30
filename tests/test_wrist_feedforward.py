"""不连接串口。测试位置领先量、张力优先、三路缩放与重复帧。"""

import math
import random

import pytest

from wrist.control.feedforward import (
    LeadModel,
    LengthRate,
    allocate_position_step,
    coordinate_lead,
    tracking_errors,
)
from wrist.geometry.model import positive_null_direction, wrist_eval

ZERO = (0.0,) * 3
MODEL = LeadModel(20.0, 3000.0, reserve=0.2)
K = (108649.77, 118527.03, -118527.03)


def run(v, pi=ZERO, limits=(500,) * 3, lo=(-8000,) * 3, hi=(8000,) * 3, **kw):
    return coordinate_lead(MODEL, 0.01, v, 1, pi, limits, lo, hi, **kw)


def test_inverse_and_sign():
    assert MODEL.seconds(0.01) * (1 - math.exp(-20 * 0.01)) == pytest.approx(0.01)
    for axis in range(2):
        for direction in (-1, 1):
            angles = [0.0, 0.0]
            angles[axis] = direction * 0.001 * (-1 if not axis else 1)
            m0, m1 = wrist_eval(0, 0), wrist_eval(*angles)
            rate = LengthRate()
            assert not rate.sample((1, 1), 1, m0.s_m[0], K, 0.02).valid
            s = rate.sample((1.01, 1.01), 1.01, m1.s_m[0], K, 0.02)
            for speed, c, r in zip(s.velocity, K, m0.r_m[axis]):
                assert speed == pytest.approx(-c * r * angles[axis] / 0.01, abs=1.0)
            assert run(s.velocity).step == tuple(round(x * MODEL.seconds(0.01)) for x in s.velocity)


def test_observer_no_differencing_duplicate_or_old_frames():
    rate = LengthRate()

    def feed(t, x, second=None, age=0.0):
        return rate.sample((t, second if second is not None else t), t + age, (x,) * 3, K, 0.02)

    assert not feed(0, 0).valid
    first = feed(0.01, 0.0001)
    assert first.valid and first.velocity == pytest.approx([k * 0.01 for k in K])
    assert not feed(0.01, 0.0002).valid
    assert not feed(0.015, 0.0002, 0.01).valid
    assert feed(0.02, 0.0002).velocity == pytest.approx(first.velocity)
    assert feed(0.03, 0.0002).velocity == ZERO
    assert feed(0.04, 0.0003).velocity[0] > 0
    assert feed(0.05, 0.00029).velocity[0] < 0
    assert not feed(0.12, 0.5).valid
    assert feed(0.13, 0.5).velocity == ZERO
    assert not feed(0.14, 2.0, age=0.06).valid
    assert not feed(0.21, 3.0).valid
    assert not feed(0.22, 3.0, 0.20).valid
    assert not feed(0.23, 4.0).valid
    assert not feed(0.21, 3.0).valid


def test_observer_rebases_after_stale_motor_without_catching_up():
    rate = LengthRate()
    rate.sample((1.0, 1.0), 1.0, ZERO, K, 0.02)
    assert not rate.sample((1.01,) * 2, 1.01, (0.001,) * 3, K, 0.02, feedback_at=(0.92,)).valid
    assert not rate.sample((1.02,) * 2, 1.02, (0.002,) * 3, K, 0.02).valid
    assert rate.sample((1.03,) * 2, 1.03, (0.002,) * 3, K, 0.02).velocity == ZERO


def test_coordinated_limit_preserves_pi_and_ratio():
    v = (1000.0, -500.0, 4000.0)
    pi = (-25, 10, 50)
    a = run(v, pi, hi=(200, 500, 75))
    assert a.pi == pi and a.ff[2] == 25
    assert a.gamma == pytest.approx(25 / a.requested[2])
    assert all(abs(x - y * a.gamma) <= 0.5 for x, y in zip(a.ff, a.requested))
    b = run(v, pi, hi=(200, 500, 75), coordinated=False)
    assert b.ff[0] > a.ff[0]
    assert a.limited == (False, False, True)
    assert a.speed_limited[2]
    c = run(v, pi, hi=(200, 500, 50))
    assert c.gamma == 0 and c.step == pi
    assert run(v, pi, limits=(10, 20, 30)).pi == (-10, 10, 30)


def test_random_bounds_and_pi_priority():
    rng = random.Random(163)
    for _ in range(1000):
        v = [rng.uniform(-9000, 9000) for _ in range(3)]
        pi = [rng.randrange(-400, 401) for _ in range(3)]
        hi = [rng.randrange(500) for _ in range(3)]
        lo = [-rng.randrange(500) for _ in range(3)]
        limits = [rng.randrange(1, 501) for _ in range(3)]
        c = run(v, pi, limits, lo, hi)
        assert 0 <= c.gamma <= 1
        for i, step in enumerate(c.step):
            bound = min(limits[i], math.floor(MODEL.speed_cps / MODEL.gain_s))
            assert lo[i] <= step <= hi[i] and abs(step) <= bound
            assert c.pi[i] == max(lo[i], -bound, min(pi[i], hi[i], bound))
            assert abs(c.ff[i]) <= 0.8 * bound
            assert abs(c.ff[i] - c.requested[i] * c.gamma) <= 0.5


def test_feedback_projection_separates_preload_and_torque():
    n = positive_null_direction(0, 0)
    r, p = wrist_eval(0, 0).r_m
    a = ([-v for v in r], p)
    dt, dr, dp = tracking_errors(a, n, [15 * x for x in n], [3 * x for x in n])
    assert (dt, dr, dp) == pytest.approx((12, 0, 0), abs=1e-10)
    assert tracking_errors(a, n, (3.457, 0, 0), ZERO)[2] == pytest.approx(-0.067, abs=0.0001)


def test_at_tension_bounds_block_outward_pi_and_ff_on_both_spool_signs():
    guard = ((0.29, 49.0, 0.3), 0.3, 49.0, (-1, -1, 1))
    a = run((1000, -500, -600), (3, -1, -5), tension_bounds=guard)
    assert a.step == ZERO and all(a.tension_limited)
    assert run(ZERO, (-4, 3, 2), tension_bounds=guard).step == (-4, 3, 2)


def test_invalid_models_and_limits():
    for args in ((0, 3000), (math.nan, 3400), (35, 0), (35, 3100, 1.0)):
        with pytest.raises(ValueError):
            LeadModel(*args)
    with pytest.raises(ValueError):
        run(ZERO, lo=(1, 0, 0))
    with pytest.raises(ValueError):
        run((0, 0, math.inf))


def test_simulation_compares_actual_motion_and_stops_on_missing_feedback():
    from tools.wrist_feedforward_sim import Case, simulate

    for mode in "ABCD":
        result = simulate(Case("static"), mode, ticks=8)
        assert result["peak_N"] < 3 and result["f_rms_N"] == 0.0
        assert result["stop"] == "ok"
    for source in ("abs", "tension", "encoder"):
        result = simulate(Case("lost", lost_source=source), "D", ticks=60)
        assert result["stop"] == f"stale_{source}" and result["ticks"] < 60
    stress = Case("saturation", (2.5, 2.5), hz=2.0, preload=20.0)
    c, d = (simulate(stress, m, ticks=50) for m in "CD")
    assert d["scaled_ticks"] > 0 and d["common_rms_N"] != c["common_rms_N"]


def test_position_feedback_delays_and_republished_samples_have_distinct_effects():
    from tools.wrist_feedforward_sim import TIMING_CASES, simulate

    cases = {case.name: case for case in TIMING_CASES}

    def score(name):
        return simulate(cases[name], "D", ticks=55)["f_rms_N"]

    assert score("abs_every_70ms") != score("cached_abs_70ms")
    assert score("abs_20ms_late") != score("cmd_20ms_late")
    assert score("fresh") != score("m28_20ms_late")


def test_increment_budget_preserves_pi_and_does_not_change_three_cable_ratio():
    result = allocate_position_step(
        (100, -50, 10), (65, -95, 0), (100,) * 3, (-500,) * 3, (500,) * 3, ff_cap=34
    )
    assert result.pi == (65, -95, 0)
    assert result.gamma == pytest.approx(0.1)
    assert result.ff == (10, -5, 1)
    assert result.step == (75, -100, 1)
    assert result.speed_limited == (True, True, False)
    assert allocate_position_step(
        (300, 0, 0), (65, 0, 0), (500,) * 3, (-500,) * 3, (500,) * 3, ff_cap=34
    ).step == (99, 0, 0)

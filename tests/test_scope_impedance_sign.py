"""阻抗、手动力矩和估计值共用一次坐标变换。"""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from types import SimpleNamespace

import wrist.control.coordinates as coordinates
import wrist.control.impedance as impedance_law
import wrist.ui.window as scope


class _FakeRate:
    """替身 RateFilter：不依赖真实时钟，直接返回设定角速度。"""

    def __init__(self, out=(0.0, 0.0)):
        self.out = out
        self.updates = []
        self.resets = 0

    def update(self, roll, pitch, now):
        self.updates.append((roll, pitch))
        return self.out

    def reset(self):
        self.resets += 1


class _Stub:
    """只提供 `_cl_tick_impedance` 用到的成员，不碰 Qt。"""

    def __init__(self):
        self._tick = SimpleNamespace(
            feedback=SimpleNamespace(now=1.0, encoder=((1.0, 0, 0), (1.0, 0, 0)))
        )
        self._axis_deg = scope.ScopeWindow._axis_deg
        self._torque_axes = lambda: (True, True)
        self._imp_tau = None
        self._imp_flags = None
        self._imp_ff = None
        self._imp_rate = _FakeRate()
        self._imp_omega = (0.0, 0.0)
        self._imp_d_tau = (0.0, 0.0)
        self.force_calls = []

    def _impedance_params(self, roll, pitch):
        return impedance_law.WristImpedanceParams(k_roll=0.5, k_pitch=0.5, d_roll=0.0, d_pitch=0.0)

    def _cl_fval(self, key, default, lo, hi):
        return 0.0

    def _stop_closed_loop(self, reason):  # 不该走到这里
        raise AssertionError(f"不应停环：{reason}")

    def _cl_tick_force(self, roll, pitch):
        self.force_calls.append((roll, pitch))


def test_impedance_roll_preserves_ui_sign(monkeypatch):
    monkeypatch.setattr(
        impedance_law, "wrist_impedance_torque", lambda *a, **k: (0.10, 0.20, impedance_law.IMP_OK)
    )
    d = _Stub()
    scope.ScopeWindow._cl_tick_impedance(d, 1.0, -2.0)
    assert d._imp_tau == (0.10, 0.20)
    assert coordinates.ui_to_model_torque(*d._imp_tau) == (-0.10, 0.20)
    assert d.force_calls == [(1.0, -2.0)]


def test_impedance_roll_sign_constant():
    assert coordinates.model_to_ui_torque(-0.10, 0.20) == (0.10, 0.20)


def test_impedance_no_target_still_stops(monkeypatch):
    """NaN 路径不能被取反掩盖：仍然停环、不调力矩链。"""
    monkeypatch.setattr(
        impedance_law,
        "wrist_impedance_torque",
        lambda *a, **k: (float("nan"), float("nan"), impedance_law.IMP_NO_TARGET),
    )
    d = _Stub()
    stopped = []
    d._stop_closed_loop = lambda reason: stopped.append(reason)
    scope.ScopeWindow._cl_tick_impedance(d, 0.0, 0.0)
    assert stopped and "非有限" in stopped[0]
    assert d.force_calls == []


def test_impedance_passes_negated_omega_to_law(monkeypatch):
    """D 项接线：`RateFilter` 的角速度必须**取负**（约定 q̇*−q̇）传进律。

    2026-11-25：`_cl_tick_impedance` 原来把 ω 硬编码成 0，D 项是死的。
    """
    seen = {}

    def _fake(ip, roll, pitch, rtgt, ptgt, droll, dpitch):
        seen.update(droll=droll, dpitch=dpitch)
        return 0.0, 0.0, impedance_law.IMP_OK

    monkeypatch.setattr(impedance_law, "wrist_impedance_torque", _fake)
    d = _Stub()
    d._imp_rate = _FakeRate((10.0, -20.0))  # 实测角速度 +10 / −20 °/s
    scope.ScopeWindow._cl_tick_impedance(d, 1.0, -2.0)
    assert seen["droll"] == -10.0
    assert seen["dpitch"] == 20.0
    assert d._imp_omega == (10.0, -20.0)  # 存原始 ω 供状态行显示


def test_impedance_zero_d_still_zero_omega_effect(monkeypatch):
    """D=0 时行为不变（ω 算出来但系数为 0 → D·ė=0）。"""
    d = _Stub()
    d._imp_rate = _FakeRate((50.0, 50.0))
    scope.ScopeWindow._cl_tick_impedance(d, 0.0, 0.0)
    assert d._imp_d_tau == (0.0, 0.0)

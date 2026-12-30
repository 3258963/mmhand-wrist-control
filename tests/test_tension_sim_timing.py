"""确认离线阶跃统计使用执行前的初值和执行后的时间戳。"""

import pytest

from tools.wrist_tension_sim import _metrics, main, simulate, verdict


def test_first_action_finishes_after_one_tick():
    assert simulate(0.2, 10, 10, ticks=1, noise=0)["metrics"]["t90"] == 1
    assert simulate(0.2, 10, 10, f0=2, ticks=1, noise=0)["metrics"]["t90"] == 0


def test_tolerance_uses_initial_force():
    assert _metrics([1.8, 1.91, 2.0], target=2, f0=1)["t90"] == 2
    assert _metrics([2.15, 2.09, 2.0], target=2, f0=3)["t90"] == 2
    assert _metrics([1.98], target=2, f0=1.9)["t90"] == 1


def test_short_simulation_reports_requested_duration(capsys):
    m = simulate(-0.05, 10, 10, noise=0, ticks=8)["metrics"]
    assert m["t90"] is None and "8 拍" in verdict(m, 2)
    assert main(["--case", "--ticks", "1", "--noise", "0"]) == 0
    assert capsys.readouterr().out.count("1/1.25") == 1


def test_duration_must_be_positive():
    with pytest.raises(ValueError):
        simulate(0.05, 10, 10, ticks=0)
    with pytest.raises(SystemExit):
        main(["--case", "--ticks", "-1"])

"""阻抗环自动调参的**序列 + 指标 + 规则**（纯函数，不碰硬件）。

被测对象是角度阶跃响应：
    档0 回基准 2s → 档1 roll+5° 6s → 档2 roll 回中 6s → 档3 roll−5° 6s
    → 档4 pitch+5° 6s        （共 26 s，可多轮迭代）
"""

import math

import pytest

import wrist.tuning.impedance as it

# ---------------- 序列 ----------------


def test_five_stages_and_duration():
    assert it.stage_count() == 5
    assert it.total_seconds() == pytest.approx(2.0 + 6.0 * 4)


def test_command_at_boundaries():
    assert it.command_at(0.0)[1] == "回基准"
    assert it.command_at(1.99)[1] == "回基准"
    assert it.command_at(2.01)[1] == "roll +"
    idx, name, kind, axis, tgt, local = it.command_at(2.01)
    assert (idx, kind, axis, tgt) == (1, it.KIND_STEP, it.ROLL, 5.0)
    assert it.command_at(8.5)[1] == "roll 回中"
    assert it.command_at(14.5)[1] == "roll −"
    assert it.command_at(20.5)[1] == "pitch +"
    assert it.command_at(999.0)[1] == "pitch +"  # 越界夹到最后一档


def test_stage_targets_are_symmetric():
    tgts = [s[3] for s in it.stages()]
    assert tgts == [0.0, 5.0, 0.0, -5.0, 5.0]


def test_summary_text_mentions_seconds():
    txt = it.summary_text()
    assert "26s" in txt and "5 档" in txt


# ---------------- 指标 ----------------


def _fake_data(alpha=1.0, os_deg=0.0, settle=0.5, tau_ratio=1.0, k=1.0):
    """造一份 5 档、每档 60 行的假数据（行间隔 0.1 s）。"""
    data = {
        "t_s": [],
        "stage": [],
        "roll_deg": [],
        "pitch_deg": [],
        "tau_roll": [],
        "tau_pitch": [],
        "alpha": [],
    }
    stg = it.stages()
    t = 0.0
    for s, (_n, _k, axis, tgt) in enumerate(stg):
        n = 60
        for j in range(n):
            frac = j / (n - 1)
            if axis is None:
                ang = 0.0
            else:
                # 一阶 + 过冲：先冲到 tgt·(1+os)，再回到 tgt
                over = (os_deg / 100.0) * abs(tgt) * (1 if tgt >= 0 else -1)
                ang = tgt if frac > 0.5 else (tgt + over) * frac / 0.5
            data["t_s"].append(t)
            data["stage"].append(str(s))
            data["roll_deg"].append(ang if axis in (None, it.ROLL) else 0.0)
            data["pitch_deg"].append(ang if axis == it.PITCH else 0.0)
            e_deg = (tgt - ang) if axis is not None else 0.0
            need = k * math.radians(e_deg)
            data["tau_roll"].append(need * tau_ratio if axis == it.ROLL else 0.0)
            data["tau_pitch"].append(need * tau_ratio if axis == it.PITCH else 0.0)
            data["alpha"].append(alpha)
            t += 0.1
    return data


def test_metrics_flags_saturation_via_alpha_min():
    m = it.metrics(_fake_data(alpha=0.4), 1.0, 1.0)
    assert m and all(e.get("alpha_min", 1.0) <= 0.4 for r in m for e in r["axes"])


def test_metrics_tau_ratio_near_one_when_unscaled():
    m = it.metrics(_fake_data(alpha=1.0, tau_ratio=1.0), 1.0, 1.0)
    ratios = [e["tau_ratio"] for r in m for e in r["axes"] if "tau_ratio" in e]
    assert ratios and all(abs(x - 1.0) < 0.05 for x in ratios)


# ---------------- 规则 ----------------


def _g(k=1.0, d=0.0, ff=0.0):
    return {"k": [k, k], "d": [d, d], "tau_ff": [ff, ff]}


def test_saturation_lowers_k():
    m = it.metrics(_fake_data(alpha=0.5), 1.0, 1.0)
    new, notes, conv = it.tune(m, _g(k=1.0))
    assert new["k"][0] == pytest.approx(0.75)  # 1.0 × 0.75
    assert conv is False


def test_big_overshoot_raises_d():
    m = it.metrics(_fake_data(alpha=1.0, os_deg=40.0), 1.0, 1.0)
    new, _, _ = it.tune(m, _g(k=1.0, d=0.0))
    assert new["d"][0] == pytest.approx(0.14 * 1.0 * 1.40)  # = 0.196


def test_mid_overshoot_gentler_d():
    m = it.metrics(_fake_data(alpha=1.0, os_deg=18.0), 1.0, 1.0)
    new, _, _ = it.tune(m, _g(k=1.0, d=0.1))
    assert new["d"][0] > 0.1


def test_no_overshoot_low_alpha_never_raises_k():
    """饱和时**不能**提 K（哪怕过冲小、整定慢）。"""
    m = it.metrics(_fake_data(alpha=0.8, os_deg=0.0), 1.0, 1.0)
    new, _, _ = it.tune(m, _g(k=1.0))
    assert new["k"][0] <= 1.0


def test_d_upper_bound():
    m = it.metrics(_fake_data(alpha=1.0, os_deg=60.0), 1.0, 1.0)
    new, _, _ = it.tune(m, _g(k=1.0, d=0.30))
    assert new["d"][0] <= it.BOUNDS["d"][1]


def test_k_bounds():
    m = it.metrics(_fake_data(alpha=0.1), 1.0, 1.0)
    new, _, _ = it.tune(m, _g(k=0.25))
    assert new["k"][0] >= it.BOUNDS["k"][0]


def test_fmt():
    assert it.fmt([1.0, 0.15]) == "1,0.15"
    assert it.fmt([0.5, 2.25]) == "0.5,2.25"

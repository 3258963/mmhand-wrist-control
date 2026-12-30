"""离线演示必须可独立打开，单步算例与控制器使用同一组约定。"""

import math
import shutil

import pytest

from tools.build_wrist_lab import DATA, LAB, SCRIPTS, main, model_data, standalone
from tools.check_wrist_lab import check_grid, evaluate_js
from wrist.control import hybrid_solve
from wrist.control.force import WristTensionParams, WristTensionState, wrist_tension_step
from wrist.control.impedance import WristImpedanceParams, wrist_impedance_torque
from wrist.control.position import (
    K_NOMINAL_ABS,
    WristCalib,
    WristControlParams,
    wrist_control_step_pid,
)
from wrist.geometry.model import positive_null_direction, wrist_eval
from wrist.settings import K_DEFAULT_SIGN

requires_node = pytest.mark.skipif(shutil.which("node") is None, reason="交叉核对可选 Node.js 18+")


def test_lab_matches_source_and_runs_without_downloads():
    assert DATA.read_text(encoding="utf-8") == model_data()
    html = standalone()
    assert html.startswith("<!doctype html>")
    assert (LAB.parents[1] / "LICENSE").read_text(encoding="utf-8") in html
    assert "default-src 'none'" in html
    assert " src=" not in html and " href=" not in html
    for resource in (*SCRIPTS, "lab.css"):
        assert html.count((LAB / resource).read_text(encoding="utf-8")) == 1


def test_lab_export_is_reproducible_and_wont_overwrite(tmp_path):
    path = tmp_path / "子目录" / "离线演示.html"
    main(["--output", str(path)])
    assert path.read_bytes() == standalone().encode()
    path.write_bytes(b"keep")
    with pytest.raises(SystemExit):
        main(["--output", str(path)])
    assert path.read_bytes() == b"keep"


@requires_node
def test_lab_grid_includes_corner_poses():
    poses = [(0, 0), (10, 15), (-25, -25), (25, 45), (14.5, -6.5)]
    count, allocations, error = check_grid(poses)
    assert (count, allocations) == (5, 40)
    assert error < 1e-8


def solve(mode, **params):
    return evaluate_js(
        """
        const {g, ...result} = Wrist.solve(args.mode, args.params);
        console.log(JSON.stringify(result));
        """,
        {"mode": mode, "params": {"roll": 0, "pitch": 0, **params}},
    )


@requires_node
def test_lab_position_and_tension_step_use_calibrated_signs():
    p = WristControlParams()
    p.kp = 0.3
    k = [s * scale for s, scale in zip(K_DEFAULT_SIGN, K_NOMINAL_ABS)]
    # 界面 ROLL 为 +2°，传给模型的是 −2°。
    raw, _ = wrist_control_step_pid(
        p,
        WristCalib(k, [0, 0]),
        None,
        0,
        0,
        -2,
        1.5,
        0.01,
        feedforward=False,
        base_counts=[0] * 3,
    )
    pos = solve("position", gain=0.3, targetR=2, targetP=1.5)
    assert pos["raw"] == raw == [17, 0, 76]
    assert pos["step"] == [17, 0, 20]
    params = WristTensionParams([5, 5, 5], 4, 0, [-s for s in K_DEFAULT_SIGN], 20, 29, 0.05)
    step, _ = wrist_tension_step(params, WristTensionState(), [4, 1, 1], 1, 0.01)
    tension = solve("tension", f1=5, f2=5, f3=5)
    assert tension["step"] == step == [-4, -5, 5]


@requires_node
def test_lab_preload_and_torque_handle_rejection_and_cap():
    pose = wrist_eval(0, 0)
    n = positive_null_direction(0, 0, pose)
    assert solve("tight", t=5)["f"] == pytest.approx([5 * x for x in n])
    assert "reason" in solve("tight", t=1)
    assert "reason" in solve("tight", t=36)
    assert "reason" in solve("force", tr=0.1, tp=0, floor=36, cap=1)
    assert solve("force", tr=0, tp=0, floor=3, cap=0.2)["alpha"] == 1
    limited = solve("force", tr=0.1, tp=0, floor=3, cap=0.2)
    assert limited["alpha"] == 0.2
    assert limited["t"] == pytest.approx(4.086749872710234)
    assert limited["achieved"] == pytest.approx([0.02, 0])


@requires_node
def test_lab_damping_opposes_measured_motion():
    p = WristImpedanceParams(0, 0, 0.1, 0.1)
    speeds = [(r, p) for r in (-10, 0, 10) for p in (-10, 0, 10)]
    requests = evaluate_js(
        """
        console.log(JSON.stringify(args.map(([wr,wp]) => Wrist.solve("impedance", {
          roll:0, pitch:0, targetR:0, targetP:0, k:0, d:0.1, wr, wp, floor:3, cap:1
        }).request)));
        """,
        speeds,
    )
    for (wr, wp), tau in zip(speeds, requests, strict=True):
        tr, tp, _ = wrist_impedance_torque(p, 0, 0, 0, 0, -wr, -wp)
        assert tau == pytest.approx([tr, tp])
        assert tau[0] * math.radians(wr) + tau[1] * math.radians(wp) <= 0


@requires_node
@pytest.mark.parametrize("index", (0, 1, 2))
def test_lab_hybrid_only_applies_position_to_the_other_cables(index):
    r = wrist_eval(0, 0).r_m
    result = hybrid_solve.solve(r, 12, 0.5, 29, return_cable=index)
    assert result and result.feasible
    z = solve("c1_position", gain=0.3, targetR=2, targetP=1.5, returnCable=index, returnN=12)
    assert z["step"][index] is None
    assert z["lo"] == pytest.approx(result.f1_lo_n)
    assert z["hi"] == pytest.approx(result.f1_hi_n)
    assert z["used"] == pytest.approx(result.f1_target_n)
    # 用裁剪后的复位绳目标重算静力平衡，不能沿用原请求的估计。
    check = hybrid_solve.solve(r, z["used"], 0.5, 29, return_cable=index)
    assert check and check.feasible
    expected = [check.f2_n, check.f3_n]
    expected.insert(index, result.f1_target_n)
    assert z["f"] == pytest.approx(expected)
    assert z["achieved"] == pytest.approx([0, 0])

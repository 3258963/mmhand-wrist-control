"""公开算例与硬件诊断入口的边界。"""

import subprocess
import sys
from pathlib import Path

import pytest

from examples import preload_demo
from tools import servo_register_baseline


def test_preload_demo_runs_without_site_packages(tmp_path):
    script = Path(preload_demo.__file__)
    result = subprocess.run(
        [sys.executable, "-X", "utf8", "-S", str(script)],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        encoding="utf8",
        check=True,
        timeout=15,
    )
    assert "[4.762, 1.019, 1.132] N" in result.stdout
    assert "[10.087, 0.500, 4.036] N" in result.stdout
    assert "回算界面力矩 [0.100, 0.000]" in result.stdout
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize(
    ("argv", "reason"),
    [
        (["--preload", "1"], "可行区间"),
        (["--preload", "31"], "可行区间"),
        (["--roll", "26"], "模型范围"),
        (["--torque", "inf", "0"], "有限数"),
        (["--pitch", "nan"], "有限数"),
    ],
)
def test_example_rejects_invalid_targets(argv, reason, capsys):
    with pytest.raises(SystemExit) as exc:
        preload_demo.main(argv)
    assert exc.value.code == 2
    assert reason in capsys.readouterr().err


def test_example_reports_allocation_saturation(capsys):
    preload_demo.main(["--roll", "10", "--pitch", "15", "--torque", "2", "0"])
    report = capsys.readouterr().out
    assert "α=0.180" in report
    assert "[29.000, 0.500, 12.650]" in report


@pytest.mark.parametrize("args", [[], ["--port", " "], ["--port", "MOCK", "--motors", "12"]])
def test_register_tool_requires_port_and_wrist_ids(args, monkeypatch):
    # tests/conftest.py 会阻止任何真实串口调用。
    monkeypatch.setattr(sys, "argv", ["servo_register_baseline", *args])
    with pytest.raises(SystemExit) as exc:
        servo_register_baseline.main()
    assert exc.value.code == 2

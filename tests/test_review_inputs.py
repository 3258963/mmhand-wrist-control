"""合成 CSV 验证离线入口，无需下载真实台架数据。"""

import json

import pytest

from tools import review_inputs as inputs
from tools import wrist_offline_review as review


def write_json(path, data):
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def manifest(tmp_path, **options):
    return write_json(tmp_path / "review.json", {"version": 1, **options})


def create_capture(tmp_path, *, start=0):
    group = {"diag": "control.csv", "encoder": "encoder.csv", "servo": "servo.csv"}
    (tmp_path / "control.csv").write_text(
        "t_s,roll_deg,pitch_deg,f1_N,f2_N,f3_N,valid_step\n"
        "0,0,0,4,1,1,1\n0.01,,,,,,0\n0.04,0,0,5,1,1,1\n",
        encoding="utf8",
    )
    (tmp_path / "encoder.csv").write_text(
        "t_s,J16,J17\n" + "".join(f"{start + i / 100},0,0\n" for i in range(5)), encoding="utf8"
    )
    # 同一时间可能出现不同类型的报文。raw 或 telem 行不能覆盖有效的绝对位置。
    (tmp_path / "servo.csv").write_text(
        "t_s,kind,M27_abs,M28_abs,M29_abs\n0,abs,0,0,0\n0,raw,,,\n0.04,abs,0,0,0\n0.04,telem,,,\n",
        encoding="utf8",
    )
    write_json(tmp_path / "calib.json", {"version": 1, "k_counts_per_m": [1000, 1000, -1000]})
    return manifest(tmp_path, captures=[group], calibration="calib.json")


def test_no_manifest_checks_geometry_only(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(review, "audit_geometry", lambda: {"failures": 0})
    monkeypatch.setattr(review, "load_inputs", lambda p: pytest.fail("unexpected data read"))
    review.main([])
    assert not list(tmp_path.iterdir())


def test_capture_filters_incomplete_packets_and_invalid_steps(tmp_path):
    location = create_capture(tmp_path)
    dataset = inputs.load_inputs(location)
    assert dataset.captures[0].diag == tmp_path.resolve() / "control.csv"
    assert inputs.load_inputs(tmp_path).captures == dataset.captures
    lag, fits, peak, usable, noise, _ = review.inspect_capture(
        dataset.captures[0], dataset.calibration
    )
    assert lag == [0, 0] and peak == 5
    assert usable == 1 and noise is None and not any(fits)
    assert dataset.calibration.zero_offset_deg == [0, 0]


def test_capture_rejects_disjoint_time_bases(tmp_path):
    group = inputs.load_inputs(create_capture(tmp_path, start=10))
    with pytest.raises(ValueError, match="公共时间段"):
        review.inspect_capture(group.captures[0], group.calibration)


def test_invalid_calibration_does_not_silently_fall_back(tmp_path):
    path = create_capture(tmp_path)
    write_json(tmp_path / "calib.json", {"version": 1, "k_counts_per_m": [1, 0, -1]})
    with pytest.raises(ValueError, match="标定无效"):
        inputs.load_inputs(path)


def test_direct_only_without_calibration(tmp_path, monkeypatch, capsys):
    cols = [f"M{m}_{k}" for m in (27, 28, 29) for k in ("abs", "tgt", "speed")]
    table = tmp_path / "motor.csv"
    table.write_text(
        "# test\nt_s," + ",".join(cols) + "\n0" + ",0" * 9 + "\n1" + ",0" * 9 + "\n",
        encoding="utf8",
    )
    path = manifest(tmp_path, direct=["motor.csv"])
    monkeypatch.setattr(review, "audit_geometry", lambda: {"failures": 0})
    monkeypatch.chdir(tmp_path.parent)
    review.main(["--data", str(path)])
    assert capsys.readouterr().out.count("样本不足") == 3


@pytest.mark.parametrize(
    "text",
    [
        "t_s,J16\n1,0\n1,1\n",
        "t_s,J16\n2,0\n1,1\n",
        "t_s,J16\nnan,0\n1,1\n",
        "t_s,J16\n",
        "t_s,J16\n0,no\n1,1\n",
        "t_s,bad\n0,1\n1,1\n",
    ],
)
def test_invalid_time_or_columns(tmp_path, text):
    file = tmp_path / "input.csv"
    file.write_text(text, encoding="utf8")
    with pytest.raises(ValueError):
        inputs.read(file, ["t_s", "J16"])


def test_duplicate_times_keep_latest_value(tmp_path):
    file = tmp_path / "input.csv"
    file.write_text("# comment\nt_s,J16\n0,1\n1,2\n1,3\n", encoding="utf-8-sig")
    assert inputs.read(file, ["t_s", "J16"]).tolist() == [[0, 1], [1, 3]]


@pytest.mark.parametrize(
    "bad",
    [
        {},
        {"direct": "runs.csv"},
        {"direct": ["../outside.csv"]},
        {"direct": ["a.csv", "a.csv"]},
        {"captures": [{"diag": "a.csv"}]},
        {"version": 3, "direct": ["a.csv"]},
    ],
)
def test_manifest_rejects_inconsistent_or_out_of_scope_files(tmp_path, bad):
    (tmp_path / "a.csv").touch()
    path = manifest(tmp_path, **bad)
    with pytest.raises(ValueError):
        inputs.load_inputs(path)


def test_missing_files_have_actionable_cli_error(tmp_path, capsys):
    with pytest.raises(SystemExit) as exc:
        review.main(["--data", str(manifest(tmp_path, direct=["missing.csv"]))])
    assert exc.value.code == 1
    message = capsys.readouterr().err
    assert "missing.csv" in message and "Traceback" not in message

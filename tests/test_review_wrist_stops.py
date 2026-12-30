"""只读复核工具应保留原始峰值，不把缺失事件、保持或阈值相等误判为急停。"""

import json

import pytest

from tools.review_wrist_stops import main, review


def session(folder, rows, events=(), *, version=2, end=True, dropped=None):
    params = dict(schema_version=version, origin_perf_counter_s=10, stop_limit_N=3)
    (folder / "parameters.json").write_text(json.dumps(params), encoding="utf-8")
    (folder / "tension.csv").write_text(
        "# test\nt_s,f1_N,f2_N,f3_N\n" + "\n".join(rows), encoding="utf-8-sig"
    )
    log = [("CL_START", {}), *events]
    if end:
        log.append(("CL_STOP", dict(rows={"tension": len(rows)}, dropped=dropped or {})))
    (folder / "events.log").write_text(
        "\n".join(json.dumps(dict(event=k, data=v)) for k, v in log), encoding="utf-8"
    )
    return folder


TRIP = ("STOP_REQUEST", dict(tension_rx_s=10.2, requested_s=10.201, hold=False))
SENT = ("STOP_WRITTEN", dict(written_s=10.205))


@pytest.mark.parametrize("version", [1, 2])
def test_peak_after_write_and_counting_by_frame(tmp_path, version):
    folder = session(
        tmp_path,
        ["0.1,3,1,1", "0.2,3.1,3.2,1", "0.21,3.6,2,1"],
        [TRIP, SENT],
        version=version,
    )
    before = {f.name: f.read_bytes() for f in folder.iterdir()}
    result = review(folder)
    assert result["max_N"] == [3.6, 3.2, 1]
    assert result["peak_s"][0] == result["last_s"] == 0.21
    assert result["above_rows"] == 2
    assert result["equal_rows"] == 1
    assert result["first_above_s"] == 0.2
    assert result["request_to_write_ms"] == pytest.approx(4)
    assert any("末帧" in note for note in result["notes"])
    assert before == {f.name: f.read_bytes() for f in folder.iterdir()}


def test_equality_and_hold_are_not_trips(tmp_path):
    folder = session(
        tmp_path,
        ["0,3,0,1"],
        [("STOP_REQUEST", {"hold": True}), ("HOLD_WRITTEN", {"written_s": 10.2})],
    )
    result = review(folder)
    assert result["nonpositive_rows"] == result["equal_rows"] == 1
    assert result["above_rows"] == result["tension_stops"] == result["stop_writes"] == 0
    assert result["request_to_write_ms"] is None


@pytest.mark.parametrize(
    "events",
    [
        [],
        [TRIP],
        [TRIP, SENT, SENT],
        [TRIP, ("STOP_WRITTEN", dict(written_s=10.15))],
        [("STOP_REQUEST", dict(tension_rx_s=10.15, requested_s=10.2)), SENT],
    ],
)
def test_ambiguous_or_mismatched_stop_has_no_duration(tmp_path, events):
    result = review(session(tmp_path, ["0.2,3.1,2,1"], events))
    assert result["request_to_write_ms"] is None
    assert any("无法" in note for note in result["notes"])


def test_missing_channels_do_not_hide_spikes_or_claim_complete_data(tmp_path):
    folder = session(tmp_path, ["0.1,,nan,4", "0.2,-1,inf,2"], end=False)
    with (folder / "events.log").open("a", encoding="utf-8") as f:
        f.write("\n{")
    result = review(folder)
    assert result["incomplete_rows"] == 2 and result["above_rows"] == 1
    assert result["max_N"] == [-1, None, 4]
    assert result["invalid_events"] == 1 and result["endings"] == 0
    assert any("不完整" in note for note in result["notes"])


def test_threshold_change_and_dropped_rows_are_reported(tmp_path):
    result = review(
        session(tmp_path, ["0,2,1,1"], [("PARAM_CHANGE", {"fmax_f": "5"})], dropped={"tension": 1})
    )
    assert result["limits_may_have_changed"] and result["dropped"]
    assert result["start_stop_N"] == 3


@pytest.mark.parametrize("timestamp", ["nan", "0.1", "-1"])
def test_invalid_times_are_rejected(tmp_path, timestamp):
    with pytest.raises(ValueError):
        review(session(tmp_path, ["0.2,1,1,1", f"{timestamp},1,1,2"]))


def test_cli_with_empty_tension_table_warns_and_omits_private_paths(tmp_path, capsys):
    main([str(session(tmp_path, []))])
    message = capsys.readouterr().out
    assert "张力表为空" in message and str(tmp_path) not in message


def test_cli_rejects_unknown_schema(tmp_path):
    with pytest.raises(SystemExit):
        main([str(session(tmp_path, [], version=3))])

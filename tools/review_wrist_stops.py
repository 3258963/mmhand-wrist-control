"""只读核对单轮腕部张力记录和主机停止事件，不访问设备。"""

import argparse
import csv
import json
import math
from pathlib import Path

CABLES = ("f1_N", "f2_N", "f3_N")


def number(value):
    """空白、非数值或非有限数据不能作为有效测量。"""
    if isinstance(value, bool):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def samples(path, limit):
    """保留各通道的极值，部分缺失的行单独计数，避免丢掉其他通道的峰值。"""
    low, high, peak_time = [None] * 3, [None] * 3, [None] * 3
    count = incomplete = above = equal = nonpositive = 0
    first_above = last = max_gap = None
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(line for line in stream if not line.startswith("#"))
        names = reader.fieldnames or []
        if any(names.count(key) != 1 for key in ("t_s", *CABLES)):
            raise ValueError("张力表缺少时间或三路张力字段，或字段重复")
        for row in reader:
            count += 1
            stamp = number(row["t_s"])
            if stamp is None or stamp < 0 or (last is not None and stamp < last):
                raise ValueError(f"第 {count} 条张力数据时间无效或倒序")
            if last is not None:
                max_gap = max(max_gap or 0, stamp - last)
            last = stamp
            forces = [number(row[k]) for k in CABLES]
            valid = [v for v in forces if v is not None]
            incomplete += int(len(valid) != 3)
            nonpositive += int(any(v <= 0 for v in valid))
            equal += int(any(v == limit for v in valid))
            if any(v > limit for v in valid):
                above += 1
                if first_above is None:
                    first_above = stamp
            for i, f in enumerate(forces):
                if f is None:
                    continue
                if low[i] is None or f < low[i]:
                    low[i] = f
                if high[i] is None or f > high[i]:
                    high[i], peak_time[i] = f, stamp
    return dict(
        rows=count,
        incomplete_rows=incomplete,
        nonpositive_rows=nonpositive,
        above_rows=above,
        equal_rows=equal,
        first_above_s=first_above,
        min_N=low,
        max_N=high,
        peak_s=peak_time,
        last_s=last,
        max_gap_s=max_gap,
    )


def events(path, origin):
    """只摘录时序信息。普通停环也会写 STOP_REQUEST，需区分保持与急停。"""
    requests, writes, endings = [], [], []
    changed = False
    has_start = False
    invalid = 0
    with path.open(encoding="utf-8-sig") as stream:
        for line in stream:
            if not line.strip():
                continue
            try:
                entry = json.loads(line)
                key, data = entry["event"], entry["data"]
                if not isinstance(data, dict):
                    raise ValueError
            except (ValueError, TypeError, KeyError):
                invalid += 1
                continue
            if key == "CL_START":
                has_start = True
            elif key == "CL_STOP":
                endings.append(data)
            elif key == "PARAM_CHANGE":
                changed |= bool({"fmax_f", "__c1"} & data.keys())
            elif key == "STOP_REQUEST" and not data.get("hold", False):
                stamp = number(data.get("requested_s"))
                trigger = number(data.get("tension_rx_s"))
                if stamp is not None and trigger is not None:
                    requests.append((stamp - origin, trigger - origin))
            elif key == "STOP_WRITTEN":
                stamp = number(data.get("written_s"))
                if stamp is None:
                    invalid += 1
                else:
                    writes.append(stamp - origin)
    end = endings[0] if len(endings) == 1 else {}
    counts = end.get("rows")
    return (
        dict(
            has_start=has_start,
            endings=len(endings),
            invalid_events=invalid,
            recorded_rows=counts.get("tension") if isinstance(counts, dict) else None,
            dropped=end.get("dropped") != {},
            limits_may_have_changed=changed,
            tension_stops=len(requests),
            stop_writes=len(writes),
        ),
        requests,
        writes,
    )


def review(folder: Path) -> dict:
    """以启动快照的直停值为固定参照，避免把行数或串口写出解释成安全结论。"""
    config = json.loads((folder / "parameters.json").read_text(encoding="utf-8-sig"))
    if not isinstance(config, dict) or config.get("schema_version") not in (1, 2):
        raise ValueError("需要 schema_version 为 1 或 2 的实验记录")
    limit = number(config.get("stop_limit_N"))
    origin = number(config.get("origin_perf_counter_s"))
    if limit is None or limit <= 0 or origin is None:
        raise ValueError("缺少有效的启动直停值或主机单调时钟原点")
    result = samples(folder / "tension.csv", limit)
    status, requests, writes = events(folder / "events.log", origin)
    notes = []
    if not result["rows"] or result["incomplete_rows"]:
        notes.append("张力表为空或含无效值，有效读数的统计可能遗漏峰值。")
    if (
        not status["has_start"]
        or status["endings"] != 1
        or status["invalid_events"]
        or status["dropped"]
        or status["recorded_rows"] != result["rows"]
    ):
        notes.append("事件或记录行数不完整，请核对原表及 CL_STOP。")
    if status["limits_may_have_changed"]:
        notes.append("出现可能影响直停值的参数变更。以下比较仍使用启动快照。")
    if result["nonpositive_rows"]:
        notes.append("存在非正读数，请检查松绳、零点、量程、方向与校准。")
    if result["last_s"] is not None and result["last_s"] in result["peak_s"]:
        notes.append("至少一路的首次最大值在末帧，后续变化未知。")
    delay = None
    first = result["first_above_s"]
    if first is not None:
        notes.append("存在高于启动直停值的读数，请复核停止事件和机械保护。")
        # 只对唯一、同一触发样本、时序自洽的一组事件计算主机耗时。
        if len(requests) == len(writes) == 1:
            ((request, trigger),) = requests
            if abs(trigger - first) <= 1e-6 and trigger <= request <= writes[0]:
                delay = 1000 * (writes[0] - request)
        if delay is None:
            notes.append("无法将首个超限样本与唯一 STOP 请求、写出事件对应。")
    elif requests:
        notes.append("存在张力停止请求，但本表未发现高于启动直停值的读数。")
    return dict(start_stop_N=limit, **result, **status, request_to_write_ms=delay, notes=notes)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="含参数、张力表和事件日志的单轮实验目录")
    args = parser.parse_args(argv)
    try:
        result = review(args.folder)
    except (ValueError, OSError, csv.Error) as exc:
        parser.error(f"不能核对实验记录，{exc}")
    print("按启动时的直停值严格比较 >，等于阈值另计。时间为主机侧时间。")
    print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
    print("写出只代表主机侧事件。此报告不能证明机械停机、卸力或实物安全。")


if __name__ == "__main__":
    main()

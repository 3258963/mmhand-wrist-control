"""从用户显式提供的清单读取已结束的离线记录，不扫描或改写运行目录。"""

from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from wrist.control.position import WristCalib, parse_wrist_calib


@dataclass(frozen=True)
class Capture:
    """同一次采集、使用同一时间基准的三张表。"""

    diag: Path
    encoder: Path
    servo: Path


@dataclass(frozen=True)
class ReviewInputs:
    direct: tuple[Path, ...]
    captures: tuple[Capture, ...]
    calibration: WristCalib | None


def load_inputs(location: Path) -> ReviewInputs:
    """路径可指向 JSON 文件，或包含 review.json 的目录。"""
    manifest = location / "review.json" if location.is_dir() else location
    if not manifest.is_file():
        raise FileNotFoundError(f"找不到数据清单 {manifest}")
    root = manifest.resolve().parent
    data = json.loads(manifest.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or data.get("version") != 1:
        raise ValueError("数据清单应为 version=1 的 JSON 对象")

    def file(name: str, ext: str) -> Path:
        if not isinstance(name, str) or not name.strip() or Path(name).anchor:
            raise ValueError(f"请填写相对于清单目录的 {ext} 文件名")
        path = (root / name).resolve()
        if not path.is_relative_to(root) or path.suffix.lower() != ext:
            raise ValueError(f"需要清单目录内的 {ext} 文件，收到 {name}")
        if not path.is_file():
            raise FileNotFoundError(f"缺少清单中指定的文件 {name}")
        return path

    direct = data.get("direct", [])
    groups = data.get("captures", [])
    if not isinstance(direct, list) or not isinstance(groups, list) or not (direct or groups):
        raise ValueError("direct 和 captures 应为列表，至少提供一组数据")
    runs = tuple(file(name, ".csv") for name in direct)
    if len(set(runs)) != len(runs):
        raise ValueError("direct 中有重复记录")
    captures = []
    for index, group in enumerate(groups, start=1):
        if not isinstance(group, dict) or not {"diag", "encoder", "servo"} <= group.keys():
            raise ValueError(f"第 {index} 组需要 diag、encoder、servo 三张表")
        capture = Capture(*(file(group[key], ".csv") for key in ("diag", "encoder", "servo")))
        if capture in captures:
            raise ValueError(f"第 {index} 组是重复记录")
        captures.append(capture)

    calibration = None
    if captures or "calibration" in data:
        if "calibration" not in data:
            raise ValueError("分析 captures 需要指定 calibration 标定文件")
        filename = file(data["calibration"], ".json")
        calibration, error = parse_wrist_calib(json.loads(filename.read_text(encoding="utf-8-sig")))
        if error:
            raise ValueError(f"{filename.name} 标定无效，{error}")
    return ReviewInputs(runs, tuple(captures), calibration)


def read(
    path: Path,
    fields: list[str],
    *,
    min_samples: int = 2,
    position_only: bool = False,
    valid_only: bool = False,
) -> np.ndarray:
    """读取以 t_s 开头的列。旧导出可能共用时间戳，只取同一时刻的末行。"""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(line for line in stream if not line.startswith("#"))
        missing = [field for field in fields if field not in (rows.fieldnames or [])]
        if missing:
            raise ValueError(f"{path.name} 缺列 {', '.join(missing)}")
        try:
            values = []
            for row in rows:
                # 先筛选有效的报文，再合并重复时间戳。旧版分表没有这两列。
                if position_only and row.get("kind", "abs") != "abs":
                    continue
                if valid_only and float(row.get("valid_step", "1") or "0") != 1:
                    continue
                values.append([float(row[k] or "nan") for k in fields])
            data = np.asarray(values)
        except (ValueError, csv.Error) as exc:
            raise ValueError(f"{path.name} 第 {rows.line_num} 行存在无效数值或 CSV 格式") from exc
    if not len(data) or not np.isfinite(data[:, 0]).all() or (np.diff(data[:, 0]) < 0).any():
        raise ValueError(f"{path.name} 的时间列无效")
    data = data[np.r_[np.diff(data[:, 0]) > 0, True]]
    if len(data) < min_samples:
        raise ValueError(f"{path.name} 至少需要 {min_samples} 个不同采样时刻")
    return data

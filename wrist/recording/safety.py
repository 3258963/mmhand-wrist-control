"""保护和操作事件立即写入，以便异常退出后核查。"""

from __future__ import annotations

import threading
from datetime import datetime
from pathlib import Path

import wrist.paths as paths
from wrist.settings import SAFETY_LOG_ON

_safety_log_path_cache: Path | None = None
_safety_file_lock = threading.Lock()


def safety_log_path() -> Path:
    global _safety_log_path_cache
    if _safety_log_path_cache is None:
        folder = paths.ROOT / "run_data" / "运行日志"
        folder.mkdir(parents=True, exist_ok=True)
        _safety_log_path_cache = folder / f"safety_{datetime.now():%Y%m%d}.log"
    return _safety_log_path_cache


def safety_log(action: str, **fields) -> None:
    """追加一行带毫秒时间戳的安全日志并立即落盘（失败静默，绝不影响控制）。"""
    if not SAFETY_LOG_ON:
        return
    try:
        detail = " ".join(f"{k}={v}" for k, v in fields.items())
        with _safety_file_lock, open(safety_log_path(), "a", encoding="utf-8") as fh:
            fh.write(f"{datetime.now():%Y-%m-%d %H:%M:%S.%f}"[:-3] + f" [{action}] {detail}\n")
            fh.flush()
    except OSError:
        pass

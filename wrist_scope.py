"""三绳腕部控制入口。无参数只开窗口，显式指定 --port 才尝试连接 P4。"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path
from tempfile import TemporaryDirectory


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="MMHand 三绳腕部控制 · J16/J17 · M27–M29")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--port", help="P4 串口名。指定后自动连接，不自动使能")
    group.add_argument("--self-check", action="store_true", help="离屏检查六种模式，不连接设备")
    parser.add_argument("--no-auto-connect", action="store_true", help="只预选串口，不自动连接")
    args = parser.parse_args(argv)
    args.auto_connect = bool(args.port and not args.no_auto_connect)
    return args


def _check_window(app, window) -> int:
    from wrist.geometry.model import wrist_eval
    from wrist.modes import MODES

    selector = window.cl_mode_combo
    if not wrist_eval(0.0, 0.0).math_valid or selector.count() != len(MODES):
        return 1
    for index, mode in enumerate(MODES):
        selector.setCurrentIndex(index)
        app.processEvents()
        if window._cl_mode != mode.key or window.connected or window.armed or window.cl_enabled:
            return 1
    if window.enc_table.rowCount() != 2 or window.servo_table.rowCount() != 3:
        return 1
    if sys.stdout:
        print("通过离线自检。6 种闭环，2 个磁编，3 台腕部电机，未连接设备。")
    return 0


def _run(args: argparse.Namespace) -> int:
    # 解析命令行后才导入 Qt。查询帮助不依赖图形环境。
    from PySide6.QtCore import QTimer
    from PySide6.QtGui import QIcon
    from PySide6.QtWidgets import QApplication

    from wrist.paths import ICON
    from wrist.ui import theme
    from wrist.ui.window import ScopeWindow

    app = QApplication([sys.argv[0]])
    app.setStyleSheet(theme.build_app_qss())
    if ICON.exists():
        app.setWindowIcon(QIcon(str(ICON)))
    window = ScopeWindow(default_port=args.port or "")
    window.show()
    if args.self_check:
        try:
            return _check_window(app, window)
        finally:
            window.close()
            app.processEvents()
    if args.auto_connect:
        QTimer.singleShot(300, window._connect)
    return app.exec()


def main(argv=None) -> int:
    args = parse_args(argv)
    if not args.self_check:
        return _run(args)
    # 在导入依赖路径常量的模块前隔离数据，自检不会读取或改写现场布局与标定。
    from wrist import paths

    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    os.environ.pop("MMHAND_TELEMETRY", None)
    with TemporaryDirectory(prefix="mmhand-check-") as temp:
        paths.ROOT = Path(temp)
        paths.RUN_DATA = paths.ROOT / "run_data"
        paths.LOG_DIR = paths.RUN_DATA / "运行日志"
        return _run(args)


if __name__ == "__main__":
    raise SystemExit(main())

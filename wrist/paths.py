"""源码从仓库根目录读写，打包程序从 exe 所在目录读写。"""

import sys
from pathlib import Path

ROOT = (
    Path(sys.executable).resolve().parent
    if getattr(sys, "frozen", False)
    else Path(__file__).resolve().parents[1]
)
RUN_DATA = ROOT / "run_data"
LOG_DIR = RUN_DATA / "运行日志"
ICON = Path(__file__).resolve().parent / "assets" / "wrist.ico"

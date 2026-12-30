"""构建 Windows 免安装目录。分发时需要连同 _internal 子目录一起打包。"""

import argparse
import sys
from pathlib import Path


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=root / "build" / "windows")
    args = parser.parse_args()
    if sys.platform != "win32":
        parser.error("请在 Windows 上构建 Windows 版本")
    from PyInstaller.__main__ import run

    output = args.output.resolve()
    if (output / "dist" / "MMHand-Wrist").exists():
        parser.error("目标已存在，请用 --output 指定新的输出目录")
    output.mkdir(parents=True, exist_ok=True)
    icon = root / "wrist" / "assets" / "wrist.ico"
    run(
        [
            "--name",
            "MMHand-Wrist",
            "--onedir",
            "--windowed",
            "--noupx",
            "--icon",
            str(icon),
            "--add-data",
            f"{icon};wrist/assets",
            "--distpath",
            str(output / "dist"),
            "--workpath",
            str(output / "work"),
            "--specpath",
            str(output),
            str(root / "wrist_scope.py"),
        ]
    )


if __name__ == "__main__":
    main()

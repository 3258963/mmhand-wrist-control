"""同步 V4 模型常量，按需导出无网络依赖的单文件演示。"""

import argparse
import json
from pathlib import Path

from examples.preload_demo import MAX_N, MIN_N, TORQUE_PRELOAD_FLOOR_N
from wrist.control.position import K_NOMINAL_ABS, MODEL_AXIS_SIGN
from wrist.geometry.model import LOW_PITCH_LIMIT_DEG, RANGE_DEG
from wrist.geometry.wrist_r_v4 import PIVOT_MM, SWAPPED_ROUTES_MM
from wrist.modes import MODES
from wrist.settings import K_DEFAULT_SIGN

LAB = Path(__file__).resolve().parents[1] / "docs" / "lab"
DATA = LAB / "v4-data.js"
SCRIPTS = ("v4-data.js", "model.js", "scene.js", "lab.js")


def model_data() -> str:
    constants = {
        "pivot": PIVOT_MM,
        "routes": SWAPPED_ROUTES_MM,
        "angles": list(RANGE_DEG.values()),
        "pitchTargetMin": LOW_PITCH_LIMIT_DEG,
        "sign": MODEL_AXIS_SIGN,
        "countsPerM": [s * k for s, k in zip(K_DEFAULT_SIGN, K_NOMINAL_ABS)],
        "bounds": [MIN_N, MAX_N],
        "floor": TORQUE_PRELOAD_FLOOR_N,
        "modes": [[mode.key, mode.name] for mode in MODES],
    }
    serialized = json.dumps(constants, ensure_ascii=False, allow_nan=False)
    return (
        "// 由 python -m tools.build_wrist_lab --sync 生成，长度单位为 mm。\n"
        f"const V4_DATA = {serialized};\n"
    )


def standalone() -> str:
    html = (LAB / "index.html").read_text(encoding="utf-8")
    replacements = {'<link rel="stylesheet" href="lab.css">': ("style", "lab.css")}
    replacements.update({f'<script src="{name}"></script>': ("script", name) for name in SCRIPTS})
    for marker, (tag, filename) in replacements.items():
        source = (LAB / filename).read_text(encoding="utf-8")
        if html.count(marker) != 1 or f"</{tag}" in source.lower():
            raise ValueError(f"请检查资源和引用 {filename}")
        html = html.replace(marker, f"<{tag}>\n{source}</{tag}>")
    license_text = (LAB.parents[1] / "LICENSE").read_text(encoding="utf-8")
    if "--" in license_text:
        raise ValueError("许可文本含不适合 HTML 注释的字符")
    return html.replace("<!doctype html>", f"<!doctype html>\n<!--\n{license_text}-->", 1)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sync", action="store_true", help="从 Python 模型重新生成前端常量")
    parser.add_argument("--output", type=Path, help="新的单文件 .html 路径")
    args = parser.parse_args(argv)
    if args.sync:
        DATA.write_text(model_data(), encoding="utf-8", newline="\n")
    if not DATA.exists() or DATA.read_text(encoding="utf-8") != model_data():
        parser.error("模型常量已变化，请先使用 --sync 并复核示例")
    if args.output:
        path = args.output
        if path.suffix.lower() != ".html" or path.exists():
            parser.error("请指定尚不存在的 .html 文件")
        contents = standalone()
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("x", encoding="utf-8", newline="\n") as stream:
            stream.write(contents)
        print(f"已导出 {path}")
    else:
        print("V4 演示常量与 Python 模型一致。")


if __name__ == "__main__":
    main()

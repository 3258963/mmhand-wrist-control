"""可选的 Node.js 交叉核对。将网页静力学结果和 Python V4 逐姿态对比。"""

import itertools
import json
import math
import shutil
import subprocess

from examples.preload_demo import MAX_N, MIN_N, TORQUE_PRELOAD_FLOOR_N
from tools.build_wrist_lab import DATA, LAB, model_data
from wrist.control.allocation import allocation_step
from wrist.control.coordinates import ui_to_model_torque
from wrist.geometry.model import positive_null_direction, wrist_eval

# 界面力矩覆盖零、小信号、正反向饱和和两轴耦合。
REQUESTS = ((0, 0), (0.1, 0), (2, 0), (-2, 0), (0, 3), (0, -3), (0.2, -0.1), (-0.7, 1.9))


def evaluate_js(program: str, arguments) -> list:
    """通过 stdin 传递输入，脚本和模型均来自仓库。"""
    node = shutil.which("node")
    if not node:
        raise RuntimeError("交叉核对需 Node.js 18 或更新版本，网页本身无需安装 Node.js")
    if DATA.read_text(encoding="utf-8") != model_data():
        raise ValueError("请先同步网页模型常量")
    sources = [DATA, LAB / "model.js"]
    script = "\n".join(p.read_text(encoding="utf-8") for p in sources)
    script += "\nconst args = JSON.parse(require('node:fs').readFileSync(0,'utf8'));\n"
    result = subprocess.run(
        [node, "-e", script + program],
        input=json.dumps(arguments),
        text=True,
        encoding="utf-8",
        check=True,
        stdout=subprocess.PIPE,
        timeout=120,
    )
    return json.loads(result.stdout)


def check_grid(poses):
    poses = list(poses)
    output = evaluate_js(
        """
        const [poses, requests] = args;
        const rows = poses.map(q => {
          const g = Wrist.pose(...q);
          const solutions = requests.map(req => {
            const z = Wrist.allocate(g, req, V4_DATA.floor);
            return [z.alpha, z.t, ...z.f, ...z.achieved];
          });
          return [[...g.length, ...g.r.flat(), ...g.n], solutions];
        });
        console.log(JSON.stringify(rows));
        """,
        [poses, REQUESTS],
    )
    worst = 0.0

    def compare(actual, expected, context):
        nonlocal worst
        for a, b in zip(actual, expected, strict=True):
            if not math.isclose(a, b, rel_tol=0, abs_tol=1e-8):
                raise ValueError(f"{context} 网页 {a} 与 Python {b} 不一致")
            worst = max(worst, abs(a - b))

    for angles, (geometry, solutions) in zip(poses, output, strict=True):
        q = tuple(map(math.radians, angles))
        pose = wrist_eval(*q)
        n = positive_null_direction(*q, pose)
        if not pose.math_valid or not pose.angle_in_range or n is None:
            raise ValueError(f"模型无效 {angles}")
        lengths = [s * 1000 for s in pose.s_m[0]]
        compare(geometry, [*lengths, *pose.r_m[0], *pose.r_m[1], *n], angles)
        for req, solution in zip(REQUESTS, solutions, strict=True):
            forces, _, alpha, info = allocation_step(
                pose.r_m,
                n,
                *ui_to_model_torque(*req),
                TORQUE_PRELOAD_FLOOR_N,
                MIN_N,
                MAX_N,
            )
            if forces is None:
                raise ValueError(f"分配失败 {angles} {req}")
            compare(
                solution,
                [alpha, info["t"], *forces, alpha * req[0], alpha * req[1]],
                (angles, req),
            )
    return len(poses), len(poses) * len(REQUESTS), worst


if __name__ == "__main__":
    count, allocations, diff = check_grid(itertools.product(range(-25, 26), range(-25, 46)))
    print(f"通过 {count} 个姿态、{allocations} 次分配，各数值最大绝对差 {diff:.3g}")

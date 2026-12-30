"""用同一姿态比较张紧和力矩分配。仅需 Python 标准库，不连接任何设备。"""

import argparse
import math
import sys
from pathlib import Path

if __name__ == "__main__" and not __package__:
    # 也支持从仓库外通过脚本绝对路径运行。
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from wrist.control.allocation import allocation_step, preload_window
from wrist.control.coordinates import model_to_ui_torque, ui_to_model_torque
from wrist.geometry.model import positive_null_direction, wrist_eval

# 模型算例的约束，不能用于认定真实装置的允许载荷。
MIN_N, MAX_N = 0.5, 29.0
TORQUE_PRELOAD_FLOOR_N = 3.0


def vector(values, digits=3):
    return "[" + ", ".join(f"{v:z.{digits}f}" for v in values) + "]"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--roll", type=float, default=0, help="模型横滚角度数")
    parser.add_argument("--pitch", type=float, default=0, help="模型俯仰角度数")
    parser.add_argument("--preload", type=float, default=5, help="张紧模式的预紧目标 t，单位 N")
    parser.add_argument(
        "--torque",
        type=float,
        nargs=2,
        default=(0.1, 0),
        metavar=("ROLL", "PITCH"),
        help="力矩模式的界面目标，单位 N·m",
    )
    args = parser.parse_args(argv)
    if not all(math.isfinite(v) for v in (args.roll, args.pitch, args.preload, *args.torque)):
        parser.error("角度、预紧和力矩都必须是有限数")
    roll, pitch = math.radians(args.roll), math.radians(args.pitch)
    pose = wrist_eval(roll, pitch)
    if not pose.math_valid or not pose.angle_in_range:
        parser.error("请在模型范围内取值，ROLL 为 −25° 至 25°，PITCH 为 −25° 至 45°")
    n = positive_null_direction(roll, pitch, pose)
    limits = preload_window(pose.r_m, n, 0, 0, MIN_N, MAX_N)
    if n is None or limits is None:
        parser.error("该姿态没有满足示例约束的正预紧方向")
    lo, hi = limits
    if not lo <= args.preload <= hi:
        parser.error(f"张紧目标不在当前可行区间 [{lo:.3f}, {hi:.3f}] N 内")

    # 张紧模式给定 t，按全正方向分配，理想模型下两轴合力矩为零。
    tight = [args.preload * share for share in n]
    print(f"模型角度 [ROLL, PITCH] = [{args.roll:g}, {args.pitch:g}] °，绳序 C1、C2、C3")
    print("三绳总长", vector(1000 * length for length in pose.s_m[0]), "mm")
    for axis, row in zip(("ROLL", "PITCH"), pose.r_m):
        print(f"{axis} 力臂", vector(1000 * v for v in row), "mm/rad")
    print("单位预紧方向", vector(n, 5))
    print(f"张紧可行区间 [{lo:.3f}, {hi:.3f}] N")
    print(f"张紧目标 t={args.preload:g} N → 三绳张力 {vector(tight)} N")

    # 力矩模式给定的是预紧下限。为实现请求，分配器可能选用更高的 t。
    request = ui_to_model_torque(*args.torque)
    forces, _, alpha, info = allocation_step(
        pose.r_m, n, *request, TORQUE_PRELOAD_FLOOR_N, MIN_N, MAX_N
    )
    if forces is None or not all(math.isfinite(v) for v in (*forces, alpha)):
        parser.error("给定力矩与预紧下限在当前姿态下没有可行分配")
    achieved = [math.fsum(r * f for r, f in zip(row, forces)) for row in pose.r_m]
    print(f"界面力矩 {vector(args.torque)} N·m，预紧下限 {TORQUE_PRELOAD_FLOOR_N:g} N")
    print(f"分配 t={info['t']:.3f} N，α={alpha:.3f} → 三绳张力 {vector(forces)} N")
    print("回算界面力矩", vector(model_to_ui_torque(*achieved)), "N·m（仅模型计算）")


if __name__ == "__main__":
    main()

"""V3 腕部（电机盒(3).f3z）的三绳长度和有符号力臂矩阵。

以 CAD 保存姿态为零位。Roll 绕 -Z，Pitch 绕随 Roll 转动的 +X。
绳长从舵机外侧出绳点量到掌端绳孔底，传感器处沿 CAD 草图折线计算。
"""

from __future__ import annotations

import argparse
import math
from typing import NamedTuple

Vec3 = tuple[float, float, float]
Matrix2x3 = tuple[Vec3, Vec3]

PIVOT_MM = (-0.082283981196, 220.0, -0.04787835776)
CABLES = ("C1", "C2", "C3")

# 装配坐标以 Y 向上。每条路线依次为舵机出绳点、下导向入口和出口、
# 传感器折点、上导向入口和出口、掌孔入口、掌孔底。
ROUTES_MM: tuple[tuple[Vec3, ...], ...] = (
    (  # C1，Pitch 绳，舵机 A
        (12.7677202225, 21.8000006676, -51.5478801727),
        (23.0177187920, 136.8502902985, -48.5478782654),
        (23.0177187920, 141.0000038147, -48.5478782654),
        (23.1853723526, 154.9232006073, -59.2685794830),
        (23.0177187920, 168.9999961853, -48.5478782654),
        (23.0177187920, 172.9999923706, -48.5478782654),
        (-0.4037391394, 270.4721641541, -26.0478782654),
        (-0.4037391394, 279.4721603394, -26.0478782654),
    ),
    (  # C2，前侧 +X，舵机 B
        (-12.9322838783, 18.0999994278, 51.4521217346),
        (22.8177189827, 137.5000000000, 48.4521198273),
        (22.8177189827, 141.0000038147, 48.4521198273),
        (22.4972915649, 155.1652240753, 59.1666316986),
        (22.8177189827, 169.5000076294, 48.4521198273),
        (22.8177189827, 172.9999923706, 48.4521198273),
        (41.0583925247, 262.0000267029, 39.4521212578),
        (41.0583925247, 267.0000076294, 39.4521212578),
    ),
    (  # C3，前侧 -X，舵机 C
        (-12.9322838783, 51.7999982834, 51.4521217346),
        (-23.1822824478, 137.5000000000, 48.4521198273),
        (-23.1822824478, 141.0000038147, 48.4521198273),
        (-22.9242515564, 155.6605052948, 62.0437717438),
        (-23.1822824478, 169.5000076294, 48.4521198273),
        (-23.1822824478, 172.9999923706, 48.4521198273),
        (-34.9416089058, 262.0000267029, 39.4521212578),
        (-34.9416089058, 267.0000076294, 39.4521212578),
    ),
)


class WristState(NamedTuple):
    lengths_mm: Vec3
    r_mm_per_rad: Matrix2x3

    @property
    def r_m(self) -> Matrix2x3:
        """以米表示的力臂矩阵，乘以牛顿单位的张力得到 N·m。"""
        roll, pitch = self.r_mm_per_rad
        return (
            (roll[0] * 1e-3, roll[1] * 1e-3, roll[2] * 1e-3),
            (pitch[0] * 1e-3, pitch[1] * 1e-3, pitch[2] * 1e-3),
        )


class _CableGeometry(NamedTuple):
    name: str
    guide_relative_mm: Vec3
    mouth_relative_mm: Vec3
    constant_length_mm: float


def _relative_to_pivot(point: Vec3) -> Vec3:
    return (
        point[0] - PIVOT_MM[0],
        point[1] - PIVOT_MM[1],
        point[2] - PIVOT_MM[2],
    )


def _prepare_geometry(name: str, route: tuple[Vec3, ...]) -> _CableGeometry:
    box_points = route[:-2]
    palm_mouth, palm_bottom = route[-2:]
    box_length = math.fsum(
        math.dist(start, end) for start, end in zip(box_points, box_points[1:])
    )
    return _CableGeometry(
        name,
        _relative_to_pivot(box_points[-1]),
        _relative_to_pivot(palm_mouth),
        box_length + math.dist(palm_mouth, palm_bottom),
    )


_GEOMETRY = tuple(_prepare_geometry(name, route) for name, route in zip(CABLES, ROUTES_MM))


def evaluate_rad(roll_rad: float, pitch_rad: float) -> WristState:
    """输入弧度。R 第一行是 Roll，第二行是 Pitch，列为 C1、C2、C3。"""
    if not math.isfinite(roll_rad) or not math.isfinite(pitch_rad):
        raise ValueError("Roll 和 Pitch 必须是有限角度")

    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cable_states = []

    for cable in _GEOMETRY:
        ax, ay, az = cable.guide_relative_mm
        bx, by, bz = cable.mouth_relative_mm

        # 掌孔先绕局部 +X 做 Pitch，再绕装配 -Z 做 Roll。
        v = by * cp - bz * sp
        w = by * sp + bz * cp
        x = bx * cr + v * sr
        y = -bx * sr + v * cr

        # 只有上导向出口到掌孔入口这一段随腕部姿态变化。
        span_mm = math.hypot(x - ax, y - ay, w - az)
        if span_mm <= 1e-9:
            raise ValueError(f"{cable.name} 的上导向出口与掌孔入口重合，无法定义力臂")

        # R = -(dL/dq)^T，保留每根绳对两轴的力矩方向。
        length_mm = cable.constant_length_mm + span_mm
        roll_arm = (ax * y - ay * x) / span_mm
        pitch_arm = (az * v - w * (ax * sr + ay * cr)) / span_mm
        cable_states.append((length_mm, roll_arm, pitch_arm))

    c1, c2, c3 = cable_states
    return WristState(
        (c1[0], c2[0], c3[0]),
        ((c1[1], c2[1], c3[1]), (c1[2], c2[2], c3[2])),
    )


def evaluate_deg(roll_deg: float, pitch_deg: float) -> WristState:
    """输入度数。返回 C1、C2、C3 的绳长和按弧度求导的 R。"""
    return evaluate_rad(math.radians(roll_deg), math.radians(pitch_deg))


def main() -> None:
    parser = argparse.ArgumentParser(description="V3 腕部绳长和力臂矩阵")
    parser.add_argument("--roll", type=float, default=0.0, help="Roll（度）")
    parser.add_argument("--pitch", type=float, default=0.0, help="Pitch（度）")
    args = parser.parse_args()

    try:
        state = evaluate_deg(args.roll, args.pitch)
    except ValueError as exc:
        parser.error(str(exc))

    print(f"V3 | Roll = {args.roll:g} deg, Pitch = {args.pitch:g} deg")
    print("Cable lengths (mm):")
    print("  " + "   ".join(f"{name} = {value:.4f}" for name, value in zip(CABLES, state.lengths_mm)))
    print("R (mm/rad), columns C1, C2, C3:")
    for joint, row in zip(("Roll ", "Pitch"), state.r_mm_per_rad):
        print(f"  {joint}  " + "  ".join(f"{value:+10.6f}" for value in row))


if __name__ == "__main__":
    main()

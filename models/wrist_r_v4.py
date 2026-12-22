"""V4 腕部几何：解析绳长、2×3 力臂矩阵、零力矩预张紧比例。纯标准库。

## 走线（决定了为什么 V1–V3 的"串联解耦"不再成立）

* **C1**：电机盒(2) → 合线盘 → 掌孔底（Pitch 绳）
* **C2 / C3**：电机盒(3) → 下导向 → 上导向 → 掌孔底（前侧 +X / −X）

一条绳会**同时经过 BASE（底座）、RING（随 Roll 转）、PALM（随 Pitch 转）**三个刚体，
所以不能再假设"roll 段只随 θ_r、pitch 段只随 θ_p"。本模块改成逐段求导求和：

    L_i   = Σ |d|，            d = p_right − p_left（每次按所属刚体变换后）
    R_ji  = −∂L_i/∂q_j = −Σ d·(∂d_right/∂q_j − ∂d_left/∂q_j) / |d|

同一刚体内的段 `∂d/∂q = 0`（整段平移），所以**只有跨刚体的段贡献力臂**。
`R` 的定义带负号，配 `τ = R f` 才是正号。

## 坐标与姿态约定

* 长度计至**掌孔底**（不是绳端）；
* CAD 保存姿态 = 零位；
* **Roll 绕 −Z**、**Pitch 绕随 Roll 一起转动的 +X**（串列：roll 是外轴）。
  这就是 `wrist_impedance.gravity_tau_sine` 里 `cos(roll)` 那个因子的来源。

## 出绳点配置

默认 swapped_exits=True 使用 V4 出绳点。当前路径只交换底座两固定点之间的绳段，
会改变绝对绳长常数，不改变长度对关节角的导数、力臂矩阵或零空间。

## 三个函数的分工

| 函数 | 给什么 | 用在哪 |
|---|---|---|
| `evaluate_rad/deg` | 总长 + 2×3 力臂（mm、mm/rad） | 控制与离线分析的**唯一**几何入口 |
| `pretension_ratio` | 零力矩预紧比例 `(1, n2/n1, n3/n1)` | 离线看"三缆该按什么比例绷" |
| `main` | CLI，打印某姿态的 L / R / 比例 | 手算核对、CAD 对拍 |

`WristState.r_m` 把 `r_mm_per_rad` 乘 1e-3 换成 m/rad —— **控制侧要的是这个**，
单位是 m/rad 才能让 `N × m/rad = N·m`。
"""

from __future__ import annotations

import argparse
import math
from typing import NamedTuple

Vec3 = tuple[float, float, float]
Matrix2x3 = tuple[Vec3, Vec3]
BASE, RING, PALM = range(3)
PIVOT_MM = (-0.082283981196, 220.0, -0.04787835776)
CABLES = ("C1", "C2", "C3")

# Fusion 草图的顶点，转到 STEP 装配坐标系。各路线从出绳点到手掌孔底。
ROUTES_MM = (
    (  # C1，Pitch 绳，舵机 A，经过合线盘
        (BASE, (12.5677180290, 21.6000008583, -50.8478784561)),
        (BASE, (2.4501894414, 145.0, -45.5478763580)),
        (BASE, (0.0, 175.0, -20.5478787422)),
        (BASE, (0.0, 180.0, -20.5478787422)),
        (RING, (-0.0000000015, 212.5, -20.5478787422)),
        (RING, (-0.0000000015, 227.5, -20.5478787422)),
        (PALM, (-0.4037391394, 270.4721641541, -26.0478782654)),
        (PALM, (-0.4037391394, 279.4721603394, -26.0478782654)),
    ),
    (  # C2，前侧 +X，舵机 B，以下为原 V3 出绳点坐标
        (BASE, (-12.9322838783, 18.0999994278, 51.4521217346)),
        (BASE, (22.8177189827, 137.5000000000, 48.4521198273)),
        (BASE, (22.8177189827, 141.0000038147, 48.4521198273)),
        (BASE, (22.4972915649, 155.1652240753, 59.1666316986)),
        (BASE, (22.8177189827, 169.5000076294, 48.4521198273)),
        (BASE, (22.8177189827, 172.9999923706, 48.4521198273)),
        (PALM, (41.0583925247, 262.0000267029, 39.4521212578)),
        (PALM, (41.0583925247, 267.0000076294, 39.4521212578)),
    ),
    (  # C3，前侧 -X，舵机 C，以下为原 V3 出绳点坐标
        (BASE, (-12.9322838783, 51.7999982834, 51.4521217346)),
        (BASE, (-23.1822824478, 137.5000000000, 48.4521198273)),
        (BASE, (-23.1822824478, 141.0000038147, 48.4521198273)),
        (BASE, (-22.9242515564, 155.6605052948, 62.0437717438)),
        (BASE, (-23.1822824478, 169.5000076294, 48.4521198273)),
        (BASE, (-23.1822824478, 172.9999923706, 48.4521198273)),
        (PALM, (-34.9416089058, 262.0000267029, 39.4521212578)),
        (PALM, (-34.9416089058, 267.0000076294, 39.4521212578)),
    ),
)

# 电机出绳点对换后，各绳仍走自己的下导向、上导向和掌孔。
_c1, _c2, _c3 = ROUTES_MM
SWAPPED_ROUTES_MM = (
    _c1,
    (_c3[0], *_c2[1:]),
    (_c2[0], *_c3[1:]),
)


class WristState(NamedTuple):
    lengths_mm: Vec3
    r_mm_per_rad: Matrix2x3

    @property
    def r_m(self) -> Matrix2x3:
        """乘以牛顿单位的张力，得到 N·m 单位的力矩。"""
        roll, pitch = self.r_mm_per_rad
        return (
            (roll[0] * 1e-3, roll[1] * 1e-3, roll[2] * 1e-3),
            (pitch[0] * 1e-3, pitch[1] * 1e-3, pitch[2] * 1e-3),
        )


class PointState(NamedTuple):
    position: Vec3
    d_roll: Vec3
    d_pitch: Vec3


def _subtract(a: Vec3, b: Vec3) -> Vec3:
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def evaluate_rad(
    roll_rad: float, pitch_rad: float, *, swapped_exits: bool = True
) -> WristState:
    """输入弧度。矩阵的行是 Roll/Pitch，列是 C1/C2/C3。"""
    if not math.isfinite(roll_rad) or not math.isfinite(pitch_rad):
        raise ValueError("Roll 和 Pitch 必须是有限角度")

    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    zero = (0.0, 0.0, 0.0)

    def point_state(body: int, point_mm: Vec3) -> PointState:
        x, y, z = _subtract(point_mm, PIVOT_MM)
        if body == BASE:
            return PointState((x, y, z), zero, zero)

        d_pitch = zero
        if body == PALM:
            y, z = y * cp - z * sp, y * sp + z * cp
            # 先求 +X 轴转动的切向导数，再将该向量随 Roll 旋转。
            d_pitch = (-z * sr, -z * cr, y)
        x, y = x * cr + y * sr, -x * sr + y * cr
        return PointState((x, y, z), (y, -x, 0.0), d_pitch)

    lengths, roll_arms, pitch_arms = [], [], []
    routes = SWAPPED_ROUTES_MM if swapped_exits else ROUTES_MM
    for cable, route in zip(CABLES, routes):
        length = roll_arm = pitch_arm = 0.0
        points = [point_state(body, point) for body, point in route]
        for (left_body, _), (right_body, _), left, right in zip(
            route, route[1:], points, points[1:]
        ):
            delta = _subtract(right.position, left.position)
            segment = math.hypot(*delta)
            if segment <= 1e-9:
                raise ValueError(f"{cable} 有重合的绳段端点，无法定义该段力臂")
            length += segment
            # R_ji = -∂L_i/∂q_j = -Σ d·(∂d/∂q_j)/|d|。同一刚体内的绳段长度恒定。
            if left_body != right_body:
                roll_arm -= _dot(delta, _subtract(right.d_roll, left.d_roll)) / segment
                pitch_arm -= _dot(delta, _subtract(right.d_pitch, left.d_pitch)) / segment
        lengths.append(length)
        roll_arms.append(roll_arm)
        pitch_arms.append(pitch_arm)

    return WristState(
        (lengths[0], lengths[1], lengths[2]),
        (
            (roll_arms[0], roll_arms[1], roll_arms[2]),
            (pitch_arms[0], pitch_arms[1], pitch_arms[2]),
        ),
    )


def evaluate_deg(
    roll_deg: float, pitch_deg: float, *, swapped_exits: bool = True
) -> WristState:
    """输入角度，返回绳长（mm）及按弧度求导的 R（mm/rad）。"""
    return evaluate_rad(
        math.radians(roll_deg), math.radians(pitch_deg), swapped_exits=swapped_exits
    )


def pretension_ratio(state: WristState) -> Vec3 | None:
    """零外载、秩为 2 时，以 C1=1 归一化。无严格全正解时返回 None。"""
    a, b, c = state.r_mm_per_rad[0]
    d, e, f = state.r_mm_per_rad[1]
    # R 的两行叉积给出零空间方向。
    n1, n2, n3 = b * f - c * e, c * d - a * f, a * e - b * d
    scale = math.hypot(a, b, c) * math.hypot(d, e, f)
    if math.hypot(n1, n2, n3) <= 1e-12 * scale:
        raise ValueError("R 矩阵接近降秩，无法确定唯一的预张紧比例")
    if min(n1, n2, n3) > 0 or max(n1, n2, n3) < 0:
        return (1.0, n2 / n1, n3 / n1)
    return None


def main() -> None:
    parser = argparse.ArgumentParser(description="V4 腕部绳长、解析力臂矩阵和预张紧比例")
    parser.add_argument("--roll", type=float, default=0.0, help="Roll 角（度）")
    parser.add_argument("--pitch", type=float, default=0.0, help="Pitch 角（度）")
    parser.add_argument("--original-exits", action="store_true", help="使用 V3 原始前侧出绳点")
    args = parser.parse_args()
    try:
        state = evaluate_deg(args.roll, args.pitch, swapped_exits=not args.original_exits)
        ratio = pretension_ratio(state)
    except ValueError as exc:
        parser.error(str(exc))
    exits = "original V3" if args.original_exits else "swapped"
    print(f"V4 | Roll = {args.roll:g} deg, Pitch = {args.pitch:g} deg | C2/C3 exits: {exits}")
    print("                  C1          C2          C3")
    print("L (mm)    " + "".join(f"{v:12.5f}" for v in state.lengths_mm))
    print("R (mm/rad)")
    for joint, row in zip(("Roll", "Pitch"), state.r_mm_per_rad):
        print(f"{joint:<10}" + "".join(f"{v:+12.6f}" for v in row))
    if ratio is None:
        print("No strictly positive zero-torque tension vector.")
    else:
        print("T1:T2:T3 = " + " : ".join(f"{v:.6f}" for v in ratio))


if __name__ == "__main__":
    main()

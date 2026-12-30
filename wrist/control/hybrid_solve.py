"""给定力臂矩阵与复位绳目标，求零外力矩下的三缆静力可行区间。
估计只用于可行性判断和可选目标限幅，保护仍依赖三路实测张力。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

#: 2×2 子块判奇异用的相对阈值，与 `wrist.geometry.model.positive_null_direction` 同量级。
_RELATIVE_RANK_EPS = 1e-6
#: `u` 的分量小于此值时视为该绳与复位绳解耦，不产生边界。
_U_EPS = 1e-12


@dataclass(frozen=True)
class HybridSolve:
    """一次解算的结果。

    Attributes:
        f2_n / f3_n: 另外两绳在当前 ``f1_n`` 下的张力，N（按编号升序，
            与 ``r_m`` 的列序一致；复位绳本身不在里面）。
        f1_lo_n / f1_hi_n: 复位绳的可行区间，N。上界不能超过复位绳自身上限。
        f1_target_n: 把请求值钳进区间后的复位绳目标，N。
        limited: 请求值是否真的被钳动了。
        feasible: 区间是否非空（False 时 ``f1_target_n`` 等于原请求值，不应使用）。
        reason: 不可行原因；可行时为空串。
    """

    f2_n: float
    f3_n: float
    f1_lo_n: float
    f1_hi_n: float
    f1_target_n: float
    limited: bool
    feasible: bool
    reason: str = ""


def solve(r_m, f1_n, f_min, f_max, tau_nm=(0.0, 0.0), return_cable: int = 0) -> HybridSolve | None:
    """解另外两绳张力 + 反解复位绳可行区间。

    Args:
        r_m: R 矩阵，``[[roll 行],[pitch 行]]``，每行 3 个（m）。
        f1_n: 复位绳张力，N（控制用目标值、显示用实测值）。
        f_min: 每根绳的张力下限，N。
        f_max: 每根绳的张力上限，N。
        tau_nm: 两轴需要的绳合力矩 (τ_roll, τ_pitch)，N·m。
        return_cable: 复位绳索引 0/1/2。

    Returns:
        HybridSolve；输入非法或 2×2 子块不可逆时返回 None。
    """
    try:
        roll = tuple(float(v) for v in r_m[0])
        pitch = tuple(float(v) for v in r_m[1])
    except (TypeError, ValueError, IndexError):
        return None
    if len(roll) != 3 or len(pitch) != 3:
        return None
    if return_cable not in (0, 1, 2):
        return None
    try:
        f1 = float(f1_n)
        lo_f = float(f_min)
        hi_f = float(f_max)
        tr, tp = float(tau_nm[0]), float(tau_nm[1])
    except (TypeError, ValueError, IndexError):
        return None
    if not all(math.isfinite(v) for v in (roll + pitch + (f1, lo_f, hi_f, tr, tp))):
        return None
    if not (0.0 <= lo_f <= hi_f) or f1 < 0.0:
        return None

    i, j = (k for k in range(3) if k != return_cable)
    a, b = roll[i], roll[j]
    c, d = pitch[i], pitch[j]
    det = a * d - b * c
    scale = a * a + b * b + c * c + d * d
    if scale <= 0.0 or abs(det) <= _RELATIVE_RANK_EPS * scale:
        return None

    r1r, r1p = roll[return_cable], pitch[return_cable]
    # u = A⁻¹·r₁，b = A⁻¹·τ（2×2 显式求逆，A⁻¹ = [[d,-b],[-c,a]]/det）
    u_i = (d * r1r - b * r1p) / det
    u_j = (-c * r1r + a * r1p) / det
    b_i = (d * tr - b * tp) / det
    b_j = (-c * tr + a * tp) / det

    f_i = b_i - u_i * f1
    f_j = b_j - u_j * f1

    lo, hi = lo_f, hi_f
    empty = False
    for u, bb in ((u_i, b_i), (u_j, b_j)):
        if abs(u) <= _U_EPS:
            # 该绳与复位绳解耦：张力不随 f₁ 变，只能整段可行或整段不可行。
            if not (lo_f <= bb <= hi_f):
                empty = True
            continue
        # f_min ≤ b − u·f₁ ≤ f_max，按 u 的符号取上下界
        lo_b = (bb - hi_f) / u if u > 0.0 else (bb - lo_f) / u
        hi_b = (bb - lo_f) / u if u > 0.0 else (bb - hi_f) / u
        lo = max(lo, lo_b)
        hi = min(hi, hi_b)

    feasible = (not empty) and lo <= hi
    if not feasible:
        return HybridSolve(
            f_i,
            f_j,
            lo,
            hi,
            f1,
            False,
            False,
            "复位绳张力可行区间为空（三绳无法同时落在张力界限内）",
        )

    target = min(max(f1, lo), hi)
    return HybridSolve(f_i, f_j, lo, hi, target, abs(target - f1) > 1e-9, True)


def describe(result: HybridSolve, return_cable: int = 0) -> str:
    """状态行用的一行摘要，例如 ``解算 C2 11.2/C3 14.3N（C1∈0.09~8.71）``。"""
    if result is None or not result.feasible:
        return "解算 无解"
    i, j = (k + 1 for k in range(3) if k != return_cable)
    hi = "∞" if not math.isfinite(result.f1_hi_n) else f"{result.f1_hi_n:.2f}"
    return (
        f"解算 C{i} {result.f2_n:.1f}/C{j} {result.f3_n:.1f}N"
        f"（C{return_cable + 1}∈{result.f1_lo_n:.2f}~{hi}）"
    )

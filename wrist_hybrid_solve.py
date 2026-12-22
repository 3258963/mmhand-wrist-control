"""混合模式静力解算：复位绳张力 ↔ 另外两绳张力 的显式互解。

## 为什么需要

混合模式控制的是「复位绳恒张力 + 其余两绳管角度」。另外两绳的张力由角度环命令的绳长间接决定。
解算的三根绳都必须落在 ``[f_min, f_max]`` 里：

* 低于 ``f_min`` → 松绳，那根绳不再参与约束，双轴控制退化成一轴；
* 高于 ``f_max`` → 过载。

静力平衡 ``R·f = τ`` 加一个已知的 ``f₁``，就能把另外两绳的张力**唯一解出来**
（两根未知、两个方程，且 2×2 子块可逆时）。

## 数学

记复位绳索引为 ``r``，另外两绳为 ``i, j``（按编号顺序）。把 R 按列拆开：

    τ = r₁·f₁ + A·[f_i, f_j]ᵀ ,      A = R[:, (i, j)] ∈ ℝ²ˣ²

于是

    [f_i, f_j]ᵀ = A⁻¹·τ − f₁·A⁻¹·r₁ = b − u·f₁          （对 f₁ 是仿射的）

``u = A⁻¹·r₁`` 就是"复位绳每 1 N 逼出另外两绳多少 N"的方向，它的倒数关系
与 :func:`wrist_hybrid_control.coupling_ratios` 完全一致（τ=0 时
``f_i = −u_i·f₁``，而 ``−u = n̂/n̂[r]``）。两个模块互为校验。

把 ``f_min ≤ b − u·f₁ ≤ f_max`` 对两绳各解一次，得到复位绳的**可行区间**：

    F₁ ∈ [max(下界), min(上界)] ∩ [f_min, f_max]

这个区间就是"这一档能不能加"的硬边界 —— 比状态行里那个 ``⚠耦合重`` 更定量。

## 约定

* ``r_m``：``wrist_eval(...).r_m``，即 R，**单位 m**（行=轴 roll/pitch，列=绳）；
* ``f1_n`` / ``f_min`` / ``f_max``：N；
* ``tau_nm``：两轴需要的绳合力矩 (τ_roll, τ_pitch)，N·m，缺省 ``(0, 0)``
  = 只算预紧的静态分布（零净绳力矩）。
  合力矩改变会移动各绳的约束，三绳交集的宽度也可能改变。
  （原先指向的 ``MMHand C1恒张力下的C2和C3张力估计.md`` 已在 2026-12-07 文档清理时
  并入 ``docs/混合模式_控制逻辑与测试调参.md`` 附录 D，那份根文档已删除。）

本模块是纯函数：无 Qt / 串口 / 全局状态，100 Hz 控制线程可直接调用。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

#: 2×2 子块判奇异用的相对阈值，与 `wrist_model.positive_null_direction` 同量级。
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


def solve(r_m, f1_n, f_min, f_max, tau_nm=(0.0, 0.0),
          return_cable: int = 0) -> HybridSolve | None:
    """解另外两绳张力 + 反解复位绳可行区间。

    Args:
        r_m: R 矩阵，``[[roll 行],[pitch 行]]``，每行 3 个（m）。
        f1_n: 复位绳张力，N（控制用**目标值**、显示用**实测值**）。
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
        return HybridSolve(f_i, f_j, lo, hi, f1, False, False,
                           "复位绳张力可行区间为空（三绳无法同时落在张力界限内）")

    target = min(max(f1, lo), hi)
    return HybridSolve(f_i, f_j, lo, hi, target, abs(target - f1) > 1e-9, True)


def describe(result: HybridSolve, return_cable: int = 0) -> str:
    """状态行用的一行摘要，例如 ``解算 C2 11.2/C3 14.3N（C1∈0.09~8.71）``。"""
    if result is None or not result.feasible:
        return "解算 无解"
    i, j = (k + 1 for k in range(3) if k != return_cable)
    hi = "∞" if not math.isfinite(result.f1_hi_n) else f"{result.f1_hi_n:.2f}"
    return (f"解算 C{i} {result.f2_n:.1f}/C{j} {result.f3_n:.1f}N"
            f"（C{return_cable + 1}∈{result.f1_lo_n:.2f}~{hi}）")

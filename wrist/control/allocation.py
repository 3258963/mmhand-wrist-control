"""将关节力矩（N·m）分配给三根绳（N）。

运行时用 allocation_step。先求力矩可实现比例 α，再按预紧下限选择可行张力。
capacity_closed_form 只查询能力，allocate_torque_priority 和 tda_solve 供对比。
"""

from __future__ import annotations

import math

TDA_OK = 0
TDA_NO_NULL = 1 << 0  # 该姿态无正零空间方向（n̂ 不存在）
TDA_SINGULAR = 1 << 1  # P 矩阵奇异（det≈0）
TDA_INFEASIBLE = 1 << 2  # 连 α=0 都不满足约束
TDA_ALPHA_CLAMPED = 1 << 3  # α < 1，力矩被缩放


def _det3(m) -> float:
    """3×3 行列式（列表的列表，row-major）。"""
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def _inv3(m):
    """3×3 逆（伴随法）。返回 None 如果奇异。"""
    det = _det3(m)
    if abs(det) < 1e-12:
        return None
    inv_det = 1.0 / det
    # 伴随矩阵 / det
    return [
        [
            (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det,
        ],
        [
            (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det,
        ],
        [
            (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det,
        ],
    ]


def _mat_vec(m, v):
    """3×3 矩阵 × 3 向量。"""
    return [m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3)]


def preload_window(r_m, null_dir, tau_roll, tau_pitch, f_min, f_max):
    """固定两轴力矩后，求三缆张力范围允许的预紧区间。区间为空时返回 None。"""
    if null_dir is None or len(null_dir) != 3:
        return None
    if any((not math.isfinite(v)) or v <= 0.0 for v in null_dir):
        return None
    P = [
        [r_m[0][0], r_m[0][1], r_m[0][2]],
        [r_m[1][0], r_m[1][1], r_m[1][2]],
        [null_dir[0], null_dir[1], null_dir[2]],
    ]
    P_inv = _inv3(P)
    if P_inv is None:
        return None
    # c = P⁻¹·[τ_r, τ_p, 0]（τ 的那一半；另一半 p·n̂ 单独算）
    c = _mat_vec(P_inv, [tau_roll, tau_pitch, 0.0])
    p_lo, p_hi = -math.inf, math.inf
    for i in range(3):
        n_i = null_dir[i]
        ci = c[i]
        if n_i > 1e-12:
            lo = (f_min - ci) / n_i
            hi = (f_max - ci) / n_i
        elif n_i < -1e-12:
            lo = (f_max - ci) / n_i
            hi = (f_min - ci) / n_i
        else:
            # n̂_i ≈ 0：该缆不受 p 影响，只能靠 τ 本身满足边界
            if not (f_min - 1e-9 <= ci <= f_max + 1e-9):
                return None
            continue
        p_lo = max(p_lo, lo)
        p_hi = min(p_hi, hi)
    if (not math.isfinite(p_lo)) or (not math.isfinite(p_hi)) or p_lo > p_hi:
        return None
    return p_lo, p_hi


def tda_solve(r_m, null_dir, tau_roll, tau_pitch, preload_t, f_min, f_max):
    """固定预紧量、按需缩小力矩的对照算法。在线路径使用 allocation_step。"""
    if null_dir is None:
        return None, TDA_NO_NULL, 0.0

    # 构造 P = [R; n^T] (3×3)
    P = [
        [r_m[0][0], r_m[0][1], r_m[0][2]],
        [r_m[1][0], r_m[1][1], r_m[1][2]],
        [null_dir[0], null_dir[1], null_dir[2]],
    ]
    P_inv = _inv3(P)
    if P_inv is None:
        return None, TDA_SINGULAR, 0.0

    # b_full = [τ_r, τ_p, t]
    b_full = [tau_roll, tau_pitch, preload_t]
    f_full = _mat_vec(P_inv, b_full)

    # 检查完整解是否在界内
    if all(f_min <= f <= f_max for f in f_full):
        return [float(f) for f in f_full], TDA_OK, 1.0

    # 超界：找最大 α 使 α·τ + 预紧仍在界内
    # b(α) = [α·τ_r, α·τ_p, t]，f(α) = P⁻¹·b(α) = α·f_τ + f_t
    # 其中 f_τ = P⁻¹·[τ_r, τ_p, 0]，f_t = P⁻¹·[0, 0, t]
    f_tau = _mat_vec(P_inv, [tau_roll, tau_pitch, 0.0])
    f_t = _mat_vec(P_inv, [0.0, 0.0, preload_t])

    # f_i(α) = α·f_tau[i] + f_t[i]，约束 f_min ≤ f_i(α) ≤ f_max
    # → α ∈ [(f_min - f_t[i]) / f_tau[i], (f_max - f_t[i]) / f_tau[i]]（f_tau[i] > 0 时）
    #   区间反转 f_tau[i] < 0 时
    lo, hi = 0.0, 1.0
    for i in range(3):
        ft = f_tau[i]
        fb = f_t[i]
        if abs(ft) < 1e-12:
            # 该缆不依赖 α，检查预紧分量自身
            if fb < f_min or fb > f_max:
                return None, TDA_INFEASIBLE, 0.0
            continue
        if ft > 0:
            a_lo = (f_min - fb) / ft
            a_hi = (f_max - fb) / ft
        else:
            a_lo = (f_max - fb) / ft
            a_hi = (f_min - fb) / ft
        lo = max(lo, a_lo)
        hi = min(hi, a_hi)

    if lo > hi:
        # 连 α=0 都不可行（预紧自身超界）
        return None, TDA_INFEASIBLE, 0.0

    alpha = min(hi, 1.0)
    if alpha < 0.0:
        return None, TDA_INFEASIBLE, 0.0

    f_d = [alpha * f_tau[i] + f_t[i] for i in range(3)]
    flags = TDA_ALPHA_CLAMPED if alpha < 1.0 - 1e-9 else TDA_OK
    return f_d, flags, alpha


TDA_PRELOAD_RAISED = 1 << 4  # 预紧被抬到 s_lo 以上（满足力矩所需）
TDA_PRELOAD_INFEASIBLE = 1 << 5  # 用户预紧下限超过 s_hi（预紧本身不可行）


def capacity_closed_form(r_m, null_dir, tau_roll, tau_pitch, t_floor, f_min, f_max):
    """沿请求方向求张力上下限和预紧下限允许的力矩能力，供分配和界面提示使用。"""
    if null_dir is None:
        return None
    if not all(math.isfinite(n) and n > 0.0 for n in null_dir):
        return None
    P = [
        [r_m[0][0], r_m[0][1], r_m[0][2]],
        [r_m[1][0], r_m[1][1], r_m[1][2]],
        [null_dir[0], null_dir[1], null_dir[2]],
    ]
    P_inv = _inv3(P)
    if P_inv is None:
        return None

    floor = float(t_floor) if math.isfinite(t_floor) else 0.0
    floor = max(0.0, floor)
    a = [f_min / null_dir[i] for i in range(3)]
    c = [f_max / null_dir[i] for i in range(3)]
    # m=0 可行性：t·n̂ 必须能落进盒子
    if max(floor, max(a)) > min(c):
        return 0.0

    k = math.hypot(tau_roll, tau_pitch)
    if k < 1e-12:
        return float("inf")  # 方向无定义：零力矩总能做
    d = [tau_roll / k, tau_pitch / k]
    u = _mat_vec(P_inv, [d[0], d[1], 0.0])
    b = [u[i] / null_dir[i] for i in range(3)]

    m_max = float("inf")
    for i in range(3):
        for j in range(3):
            den = b[j] - b[i]
            if den > 1e-12:
                m_max = min(m_max, (c[j] - a[i]) / den)
    for i in range(3):
        if b[i] > 1e-12:
            m_max = min(m_max, (c[i] - floor) / b[i])
    return max(0.0, m_max)


def allocation_step(r_m, null_dir, tau_roll, tau_pitch, t_floor, f_min, f_max, alpha_cap=1.0):
    """先确定目标力矩可实现的比例 α，再在可行区间选取预紧量。

    返回三缆目标（N）、标志、α 和诊断字典。无解时目标为 None。
    """
    info = {}
    if null_dir is None:
        return None, TDA_NO_NULL, math.nan, info
    if not all(math.isfinite(n) and n > 0.0 for n in null_dir):
        return None, TDA_NO_NULL, math.nan, info
    P = [
        [r_m[0][0], r_m[0][1], r_m[0][2]],
        [r_m[1][0], r_m[1][1], r_m[1][2]],
        [null_dir[0], null_dir[1], null_dir[2]],
    ]
    P_inv = _inv3(P)
    if P_inv is None:
        return None, TDA_SINGULAR, math.nan, info

    floor = float(t_floor) if math.isfinite(t_floor) else 0.0
    floor = max(0.0, floor)
    cap = float(alpha_cap) if math.isfinite(alpha_cap) else 1.0
    cap = min(1.0, max(0.0, cap))
    a = [f_min / null_dir[i] for i in range(3)]
    c = [f_max / null_dir[i] for i in range(3)]

    # ---- 零力矩：只需预紧（t 取"刚好不松"与下限的较大者）
    k = math.hypot(tau_roll, tau_pitch)
    if k < 1e-12:
        s_lo0 = max(a)
        s_hi0 = min(c)
        if max(floor, s_lo0) > s_hi0:
            return None, TDA_PRELOAD_INFEASIBLE, math.nan, info
        t = max(floor, s_lo0)
        f_d = [t * null_dir[i] for i in range(3)]
        raised = floor < s_lo0 - 1e-12
        info.update(k=0.0, m_max=float("inf"), m=0.0, t=t, s_lo=s_lo0, alpha=1.0, cap_limited=False)
        return f_d, (TDA_PRELOAD_RAISED if raised else TDA_OK), 1.0, info

    # ---- m=0 可行性（预紧下限太高 / 界自相矛盾）
    if max(floor, max(a)) > min(c):
        return None, TDA_PRELOAD_INFEASIBLE, math.nan, info

    # ---- 闭式能力（与 capacity_closed_form 同一段逻辑，内联避免重复求逆）
    d = [tau_roll / k, tau_pitch / k]
    u = _mat_vec(P_inv, [d[0], d[1], 0.0])
    b = [u[i] / null_dir[i] for i in range(3)]
    m_max = float("inf")
    for i in range(3):
        for j in range(3):
            den = b[j] - b[i]
            if den > 1e-12:
                m_max = min(m_max, (c[j] - a[i]) / den)
    for i in range(3):
        if b[i] > 1e-12:
            m_max = min(m_max, (c[i] - floor) / b[i])
    m_max = max(0.0, m_max)
    if m_max <= 0.0:
        return None, TDA_PRELOAD_INFEASIBLE, math.nan, info

    # ---- α：沿方向缩到能力内（再受安全系数约束）
    alpha = min(cap, m_max / k) if math.isfinite(m_max) else cap
    alpha = min(1.0, max(0.0, alpha))
    cap_limited = alpha < min(1.0, m_max / k) - 1e-12 if math.isfinite(m_max) else False
    m = alpha * k

    # ---- t 反解：满足力矩所需的最小预紧，且不低于下限
    f_tau = [m * u[i] for i in range(3)]
    s_lo = max((f_min - f_tau[i]) / null_dir[i] for i in range(3))
    s_hi = min((f_max - f_tau[i]) / null_dir[i] for i in range(3))
    if not (math.isfinite(s_lo) and math.isfinite(s_hi)):
        return None, TDA_INFEASIBLE, math.nan, info
    t = max(s_lo, floor)
    if t > s_hi:
        # 数值贴边（m 恰好等于能力）：夹进区间，避免一根缆破界 1e-15
        t = max(s_lo, s_hi)
    if s_lo > s_hi + 1e-9:
        return None, TDA_INFEASIBLE, math.nan, info

    f_d = [f_tau[i] + t * null_dir[i] for i in range(3)]
    raised = (t > floor + 1e-12) and (floor < s_lo - 1e-12)
    flags = TDA_PRELOAD_RAISED if raised else TDA_OK
    info.update(k=k, m_max=m_max, m=m, t=t, s_lo=s_lo, alpha=alpha, cap_limited=cap_limited)
    return f_d, flags, alpha, info


def allocate_torque_priority(r_m, null_dir, tau_roll, tau_pitch, t_floor, f_min, f_max):
    """保留力矩优先的对照求解器，用于离线核对预紧与张力约束。"""
    f_d, flags, alpha, _info = allocation_step(
        r_m, null_dir, tau_roll, tau_pitch, t_floor, f_min, f_max, alpha_cap=1.0
    )
    if f_d is None:
        return None, flags, math.nan
    if alpha < 1.0 - 1e-9:
        # 旧契约：α≠1 → 视为"该力矩做不到"
        return None, flags | TDA_INFEASIBLE, math.nan
    return f_d, flags, 1.0


def torque_capacity(r_m, null_dir, t_floor, f_min, f_max, axis=1, sign=1.0, tol=1e-6, hi=50.0):
    """当前位姿/预紧下可实现的 |τ| 上限 [N·m]（沿 `axis`：0=roll, 1=pitch）。

    ⚠ 方向不对称：`R` 的力臂对不同转向不同，所以必须传 `sign`（+1/-1，
    取目标力矩的符号）。V4 几何 θ=0、f∈[0.5,30]：pitch +2.45 / −0.53、
    roll +0.40 / −0.36 N·m（旧 1.0 几何是 pitch +0.50 / −1.44，方向正好相反）。

    二分找 `s_lo(τ) = s_hi(τ)` 的根；不可行返回 0.0。
    用于"超能力拒绝/钳制"与状态行显示。
    """
    if null_dir is None or not all(math.isfinite(n) and n > 0.0 for n in null_dir):
        return 0.0
    sg = 1.0 if sign >= 0.0 else -1.0

    def feasible(tau):
        tr, tp = (sg * tau, 0.0) if axis == 0 else (0.0, sg * tau)
        f, _fl, _a = allocate_torque_priority(r_m, null_dir, tr, tp, t_floor, f_min, f_max)
        return f is not None

    if not feasible(tol):
        return 0.0
    lo, up = tol, float(hi)
    if feasible(up):
        return up
    for _ in range(40):
        mid = 0.5 * (lo + up)
        if feasible(mid):
            lo = mid
        else:
            up = mid
    return lo

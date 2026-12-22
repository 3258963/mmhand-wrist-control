"""绳驱二轴腕部几何核心：θ → (总绳长 L[3], 力臂 R[2][3])，纯函数，无状态。

无 Qt / 串口 / 全局可变状态 / 动态分配。

## 现在的几何是 V4（2026-12-09 切换）

`wrist_eval()` 直接转调 `models/wrist_r_v4.evaluate_rad()`，**不再**用本文件里的
"串联解耦投影式"。V4 把每根绳拆成 8 个端点、7 段，每点按所属刚体（BASE/RING/PALM）
变换，段长逐段勾股求和、力臂逐段链式求导：

    d   = p_right − p_left
    L_i = Σ |d|
    R_ji = −∂L_i/∂q_j = −Σ d·(∂d_right/∂q_j − ∂d_left/∂q_j) / |d|

同一刚体内的段 `∂d/∂q = 0`（整段平移），只有跨刚体的段贡献力臂。

**为什么要换**：旧模型假设"roll 段只随 θ_r、pitch 段只随 θ_p"（`l_i = s_i^(r)+s_i^(p)`），
在 V4 的真实走线下（C1 过合线盘、C2/C3 过上导向）这个假设不成立 —— 一条绳会同时
经过两个刚体。所以 V4 直接给总长，不再拆轴。

## `s_m` 的兼容拆分（重要，容易踩）

V4 只给**总长**，但下游有代码按"分轴"读。约定：

    s_m[ROLL][i]  = 总长 L_i        ← 唯一有值的一行
    s_m[PITCH][i] = 0.0             ← 恒为 0

所以 `s_m[ROLL][i] + s_m[PITCH][i]` 仍然等于总长（旧代码常这么写，恰好还好使），
但**单独读 `s_m[PITCH]` 会静默得到 0** —— 分轴前馈会失效。
`wrist_control_law` 里的分轴前馈已按"单轴走到目标、另一轴保持反馈"重算总长差来规避。

## 单位与方向

输入 rad，输出 m；`τ = R·f` 里 f 用 N → τ 得 N·m。
`R ≡ r_m = −∂L/∂θ`（**带负号**），配 `τ = R f` 才是正号；有限差分已验证。
θ=0 时 V4 的 R 与所有 1.0/2.0 文档里的数值都不同（见 docs/公式总表 A4）。

## 本文件里剩下的旧几何

`SEG_PROJ_M` / `_segment_length_and_arm` 是 1.0/2.0 时代的串联解耦常数与单段求值，
**控制路径已不经过它们**，只留给出讲解图的老脚本。别照着它们写新公式。

## 对应 C 结构

    wrist_compute_R_rad(&ctx, roll_rad, pitch_rad, &state)  → state.R_m[2][3]

⚠ C 侧（H7 包 `wrist_r.c`）是否已同步到 V4 走线，**需单独核对**；本模块的
V4 实现是 Python 侧事实源。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

# ---- V4 几何源（2026-12-09 切换）----
# C1 走电机盒(2) 合线盘、C2/C3 走电机盒(3) 导向；默认对换前侧两处出绳点
# （原 V3 安装传 swapped_exits=False）。纯函数、只用标准库。
from models import wrist_r_v4 as _v4  # noqa: E402

ROLL = 0
PITCH = 1
N_CABLES = 3

# ⚠ **V4 之后这张表不再是控制用的几何**：`wrist_eval` 走 `models/wrist_r_v4.py` 的
# 多刚体逐段求和，不再读这里。本表是 1.0/2.0 时代的"串联解耦"投影常数
# (u1,u2,v1,v2,h)，现在只剩两个用途：
#   ① `tools/gen_arm_explain.py` 出讲解图（画的是老模型，别拿它算控制量）；
#   ② `_segment_length_and_arm` 这个**已无人调用**的保留函数（见其注释）。
# 来源：H7 包 src/wrist_default_model.c（由 data/geometry_source.json 生成，
# geometry source_sha256=952e9c40…，C2/C3 P03/P04 已修正版，未经实机标定）。
# 禁止手改数值：几何变更须改 geometry_source.json 后由 tools/generate_model.py
# 重新生成，并重跑网格对拍测试。
SEG_PROJ_M = (
    (  # ROLL 行（θr 求值，P4–P5 段）
        (5.000000000e-04, -5.000000000e-03, 2.500000000e-03, -1.800000000e-02, 3.000000000e-03),   # C1
        (-2.700000000e-02, -5.000000000e-03, -3.250000000e-02, -1.800000000e-02, 4.000000000e-03),  # C2
        (2.700000000e-02, -5.000000000e-03, 3.750000000e-02, -1.800000000e-02, 4.000000000e-03),    # C3
    ),
    (  # PITCH 行（θp 求值，P6–P7 段）
        (6.000000000e-03, -5.800000000e-02, 3.247216913e-02, -5.300000002e-02, -1.785426117e-04),  # C1
        (6.000000000e-03, 1.200000000e-02, 2.200000000e-02, 1.250000000e-02, 2.835870693e-04),      # C2
        (6.000000000e-03, 1.200000000e-02, 2.200000000e-02, 1.249999999e-02, 6.283587067e-03),      # C3
    ),
)

# 工作角范围（deg）与低置信分区。低 pitch 区来自当前 CAD 几何关注区
# （C1 pitch 段在 −25° 仅 3.9 mm），不是数学奇异边界。
RANGE_DEG = {ROLL: (-25.0, 25.0), PITCH: (-25.0, 45.0)}
LOW_PITCH_LIMIT_DEG = -24.0

# 仅浮点数值退化下限（与 H7 numerical_min_length_m 一致），不是工程安全门限。
NUMERICAL_MIN_LENGTH_M = 1e-8

# 与 H7 wrist_default_config 一致的数值阈值（数值语义，非工程判定）。
_RELATIVE_RANK_EPS = 1e-6
_POSITIVE_NULL_EPS = 1e-6


def _segment_length_and_arm(theta_rad: float, axis: int, cable: int) -> tuple[float, float]:
    """【保留但无人调用】1.0/2.0 的"单段"求值：返回 (段长 m, 有效力臂 m)。

    axis∈{ROLL,PITCH}、cable∈0..2。用 `SEG_PROJ_M` 的五个投影数，按
        v' = R(θ)·v,  d = v'−u,  s = √(d1²+d2²+h²),  r = (d1·v'2−d2·v'1)/s
    算单段。**V4 几何不分"每段只跨一个关节"**，控制路径已改走
    `models/wrist_r_v4.evaluate_rad`（一次给总长 + 2×3 有符号力臂）。

    留着的唯一原因：有脚本/测试按名字引用它做历史对照（`_check_len_1deg.py`
    还独立抄了一份来防"同源错觉"）。**新代码不要调用**。
    """
    u1, u2, v1, v2, h = SEG_PROJ_M[axis][cable]
    c = math.cos(theta_rad)
    sn = math.sin(theta_rad)
    vp1 = v1 * c - v2 * sn
    vp2 = v1 * sn + v2 * c
    d1 = vp1 - u1
    d2 = vp2 - u2
    seg = math.sqrt(d1 * d1 + d2 * d2 + h * h)
    return seg, (d1 * vp2 - d2 * vp1) / seg


class WristModelOut:
    """wrist_eval 结果快照。r_m/s_m[轴][绳]；标志语义见 wrist_r.h。"""

    __slots__ = ("r_m", "s_m", "math_valid", "low_pitch_zone", "angle_in_range")

    def __init__(self) -> None:
        self.r_m = [[0.0] * N_CABLES, [0.0] * N_CABLES]
        self.s_m = [[0.0] * N_CABLES, [0.0] * N_CABLES]
        self.math_valid = False
        self.low_pitch_zone = False
        self.angle_in_range = False


def _axis_in_range(axis: int, theta_rad: float) -> bool:
    lo, hi = RANGE_DEG[axis]
    return math.radians(lo) <= theta_rad <= math.radians(hi)


def wrist_eval(roll_rad: float, pitch_rad: float) -> WristModelOut:
    """一次求值：R 矩阵 + 绳长 + 诊断标志。输入 rad，输出 m。

    **2026-12-09：几何切到 V4 模型**（`models/wrist_r_v4.py`）。
    C1 走电机盒(2) 合线盘、C2/C3 走电机盒(3) 导向。V4 直接给出
    「总绳长 + 2×3 有符号力臂」，不再有"每段只跨一个关节"的串联假设。

    s_m 的兼容拆分：`s_m[ROLL][i] = 总长`、`s_m[PITCH][i] = 0`，
    两者相加 = 总长。调用方**逐轴使用 s_m 的地方必须改读总长**
    （例如分轴前馈；已知问题，见 tests）。

    math_valid=False 时 r_m/s_m 内容不可用（调用方必须检查）。
    越界角度仍给出数学结果（离线可核对），angle_in_range=False。
    """
    out = WristModelOut()
    valid = True
    try:
        st = _v4.evaluate_rad(roll_rad, pitch_rad)
    except (ValueError, TypeError):
        out.math_valid = False
        return out
    lengths_mm, r_m = st.lengths_mm, st.r_m
    for cable in range(N_CABLES):
        total = lengths_mm[cable] * 1e-3          # mm -> m
        out.s_m[ROLL][cable] = total              # 总长记在 ROLL 行（2.0 约定）
        out.s_m[PITCH][cable] = 0.0
        for axis in (ROLL, PITCH):
            out.r_m[axis][cable] = r_m[axis][cable]
            if not math.isfinite(out.r_m[axis][cable]):
                valid = False
        if (not math.isfinite(total)) or total <= NUMERICAL_MIN_LENGTH_M:
            valid = False
    out.math_valid = valid
    out.angle_in_range = _axis_in_range(ROLL, roll_rad) and _axis_in_range(PITCH, pitch_rad)
    out.low_pitch_zone = pitch_rad <= math.radians(LOW_PITCH_LIMIT_DEG)
    return out


def positive_null_direction(roll_rad: float, pitch_rad: float,
                            out_model: "WristModelOut | None" = None) -> tuple[float, float, float] | None:
    """单位右零空间方向（取向全正）；该姿态无全正内部预紧方向时返回 None。

    out_model：调用方已求过同一 (roll_rad, pitch_rad) 的 wrist_eval 结果时
    传入复用，省掉内部一次重复求值（张力守卫 100Hz 等高频路径用）；缺省
    行为与原版完全一致。

    与 H7 analyze_matrix 同口径：两行归一化叉积，秩阈/正分量阈 1e-6；
    存在 α≠0 使 α·n 全正当且仅当 n 全正或全负（允许统一翻转符号）。
    仅表示内部预紧方向存在，不表示任意张力/负载可实现。
    """
    out = out_model if out_model is not None else wrist_eval(roll_rad, pitch_rad)
    if not out.math_valid:
        return None
    a = out.r_m[ROLL]
    b = out.r_m[PITCH]
    na = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    nb = math.sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2])
    if na <= 0.0 or nb <= 0.0:
        return None
    a = [x / na for x in a]
    b = [x / nb for x in b]
    w = (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )
    nw = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    if (not math.isfinite(nw)) or nw <= _RELATIVE_RANK_EPS:
        return None
    n = (w[0] / nw, w[1] / nw, w[2] / nw)
    if all(x > _POSITIVE_NULL_EPS for x in n):
        return n
    if all(x < -_POSITIVE_NULL_EPS for x in n):
        return (-n[0], -n[1], -n[2])
    return None


# ---------------------------------------------------------------- 力封闭可行域
# 2026-12-09 实测（V4 几何）：**整个工作域都有全正零空间方向** ——
#   轴线扫描 roll ≈ −105°…+85°、pitch ≈ −40°…+85° 才出现无解，
#   而 `RANGE_DEG`（roll ±25、pitch −25…+45）全部可行，四角也全可行。
# 因此这里的"内接矩形"直接取工作域本身；包络取实测轴线边界用于提示文案。
#
# **2026-11-23 起控制路径不再钳制**：`_force_geo` 用**真实位姿**求 n̂，求不到就
# 如实报"该位姿力封闭失败"。内接矩形只保留给"显示/兜底钳制"这类非控制用途。
FORCE_CLOSURE_ROLL_DEG = (-25.0, 25.0)
FORCE_CLOSURE_PITCH_DEG = (-25.0, 45.0)
FORCE_CLOSURE_ENVELOPE_ROLL_DEG = (-105.0, 85.0)
FORCE_CLOSURE_ENVELOPE_PITCH_DEG = (-40.0, 85.0)


def clamp_force_closure(roll_rad: float, pitch_rad: float
                        ) -> "tuple[float, float, bool]":
    """把 (roll, pitch) [rad] 钳进力封闭可行域。

    Returns:
        (钳后 roll_rad, 钳后 pitch_rad, 是否被钳过)

    NaN/Inf 退回区域中心（roll=0, pitch=0）并标记被钳。
    """
    lo_r = math.radians(FORCE_CLOSURE_ROLL_DEG[0])
    hi_r = math.radians(FORCE_CLOSURE_ROLL_DEG[1])
    lo_p = math.radians(FORCE_CLOSURE_PITCH_DEG[0])
    hi_p = math.radians(FORCE_CLOSURE_PITCH_DEG[1])
    if not (math.isfinite(roll_rad) and math.isfinite(pitch_rad)):
        return 0.0, 0.0, True
    r2 = min(max(roll_rad, lo_r), hi_r)
    p2 = min(max(pitch_rad, lo_p), hi_p)
    return r2, p2, (r2 != roll_rad or p2 != pitch_rad)

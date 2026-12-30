"""逐缆张力内环与力矩分配接口。

张力、张紧使用 wrist_tension_step。力矩、阻抗使用 wrist_force_v2_step，
由 allocation_step 分配目标。两条路径都把张力误差（N）转换为位置增量（counts）。
"""

from __future__ import annotations

import math

FORCE_OK = 0
FORCE_STALE = 1 << 0  # 样本过期/缺失：冻结
FORCE_OVERLOAD = 1 << 1  # 任一缆 f > f_max：调用方停闭环
FORCE_TDA_INFEASIBLE = 1 << 3  # TDA 不可行（无零空间/预紧超界）
FORCE_SENSOR_FAULT = 1 << 4  # 张力读数物理不可能（< F_SENSOR_MIN_N）：停闭环

# 过大的负值视为通道故障。钳为零会产生持续收绳的正误差。
F_SENSOR_MIN_N = -2.0
FORCE_NO_NULL = 1 << 6
STALE_MS = 100.0

# 台架等效刚度仅作参考。界面直接给出增益，不用它折算张力。
ROPE_STIFFNESS_N_PER_MM = 5.5
# 算法缺省值，运行时优先采用面板的积分贡献上限。
TENSION_I_TERM_LIM_ENABLED = True
TENSION_I_TERM_LIM_COUNTS = 5.0


def tension_i_term_lim_counts(*_ignored) -> float:
    """未显式传入积分贡献限幅时，返回默认上限（counts）。"""
    return TENSION_I_TERM_LIM_COUNTS if TENSION_I_TERM_LIM_ENABLED else 0.0


D_TERM_MAX_FRAC = 0.8


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and math.isfinite(v)


def tension_d_err_counts(
    kd: float,
    e_now: float,
    e_prev: float,
    dt: float,
    max_step: float,
    d_filt_prev: float = 0.0,
    alpha: float = 0.3,
) -> tuple:
    """对张力误差做差分和一阶低通，按单拍步长的固定比例限幅。返回 D 项和滤波值。"""
    if not (
        _finite(kd)
        and _finite(e_now)
        and _finite(e_prev)
        and _finite(dt)
        and _finite(max_step)
        and _finite(d_filt_prev)
    ):
        return 0.0, 0.0
    if kd <= 0.0 or dt <= 0.0 or max_step <= 0.0:
        return 0.0, 0.0
    raw = (e_now - e_prev) / dt
    a = min(1.0, max(0.0, alpha))
    d_filt = a * raw + (1.0 - a) * d_filt_prev
    lim = D_TERM_MAX_FRAC * max_step
    return max(-lim, min(lim, kd * d_filt)), d_filt


def _sample_prelude(f_n, age_ms: float, dt: float, f_max: float):
    """先查各有效通道过载，再区分断线、故障与轻微零漂。"""
    if (
        not isinstance(f_n, (list, tuple))
        or len(f_n) != 3
        or not _finite(age_ms)
        or not 0.0 <= age_ms <= STALE_MS
        or not _finite(dt)
        or dt <= 0
    ):
        return None, FORCE_STALE
    if any(_finite(v) and v > f_max for v in f_n):
        return None, FORCE_OVERLOAD
    if not all(_finite(v) for v in f_n):
        return None, FORCE_STALE
    if any(v < F_SENSOR_MIN_N for v in f_n):
        return None, FORCE_SENSOR_FAULT
    return [max(0.0, v) for v in f_n], FORCE_OK


def _check_common(kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim):
    """校验三路增益、方向、步长、行程和积分限制，统一为数值类型。"""
    for name, v in (("kp", kp), ("ki", ki)):
        if not _finite(v) or v < 0.0:
            raise ValueError(f"{name} 需为非负有限数")
    if (
        not isinstance(trim_sign, (list, tuple))
        or len(trim_sign) != 3
        or any(v not in (-1, 1) for v in trim_sign)
    ):
        raise ValueError("trim_sign 需为长度 3 的 ±1 数组")
    for name, v in (("max_trim", max_trim), ("max_step", max_step), ("f_max", f_max)):
        if not _finite(v) or v <= 0.0:
            raise ValueError(f"{name} 需为正数")
    if not _finite(deadband) or deadband < 0.0:
        raise ValueError("deadband 需为非负有限数")
    if i_term_lim is not None and (not _finite(i_term_lim) or i_term_lim < 0.0):
        raise ValueError("i_term_lim 需为非负有限数")
    return (
        float(kp),
        float(ki),
        [float(v) for v in trim_sign],
        float(max_trim),
        float(max_step),
        float(f_max),
        float(deadband),
        float(i_term_lim) if i_term_lim is not None else float(max_trim),
    )


def _incr_step(
    e_i: float,
    integ_i: float,
    resid_i: float,
    kp: float,
    ki: float,
    dt: float,
    max_step: float,
    i_term_lim: float,
    d_term: float = 0.0,
    ff_term: float = 0.0,
) -> tuple:
    """把增量控制器的输出累加到小数残差，四舍五入后留下不足一个计数的部分。

    本拍使用上拍积分。输出饱和时允许误差向反方向消除积分。
    """
    lim_state = (i_term_lim / ki) if ki > 0.0 else 0.0
    if ki > 0.0:  # 状态上限：每拍都夹，不看是否积分
        integ_i = max(-lim_state, min(lim_state, integ_i))
    i_term = max(-i_term_lim, min(i_term_lim, ki * integ_i))
    # `d_term`：误差微分 D（标准 PID，加成对比项）
    raw = kp * e_i + i_term + (d_term if d_term else 0.0) + (ff_term if ff_term else 0.0)
    du = max(-max_step, min(max_step, raw))
    if ki > 0.0 and (abs(raw) < max_step or raw * e_i < 0.0):
        integ_i += e_i * dt
        integ_i = max(-lim_state, min(lim_state, integ_i))
    resid_i += du
    step = int(round(resid_i))
    resid_i -= step
    return integ_i, resid_i, step


def length_ff_counts(k_list, length_m, length_ref_m, gain=1.0) -> list:
    """计算逐绳补偿 gain × k × ΔL。缺参考值、增益关闭或输入无效时三路都返回零。"""
    if length_ref_m is None or gain <= 0.0:
        return [0.0, 0.0, 0.0]
    out = []
    for i in range(3):
        try:
            k_i = float(k_list[i])
            dl = float(length_m[i]) - float(length_ref_m[i])
        except (TypeError, ValueError, IndexError):
            return [0.0, 0.0, 0.0]
        v = gain * k_i * dl
        if not math.isfinite(v):
            return [0.0, 0.0, 0.0]
        out.append(v)
    return out


def parse_per_cable(text, default, lo: float = 0.0, hi: float = 1e9, name: str = "参数"):
    """接受一个共用值或三个逐缆值。空输入使用默认值，非法值返回 None。"""
    raw = "" if text is None else str(text).strip()
    if not raw:
        if isinstance(default, (int, float)):
            base = [float(default)] * 3
        else:
            try:
                base = [float(v) for v in default]
            except (TypeError, ValueError):
                return None
            if len(base) != 3:
                return None
        return base if all(_finite(v) and lo <= v <= hi for v in base) else None
    parts = [p.strip() for p in raw.replace("，", ",").replace(";", ",").split(",")]
    parts = [p for p in parts if p != ""]
    try:
        vals = [float(p) for p in parts]
    except (TypeError, ValueError):
        return None
    if len(vals) == 1:
        vals = vals * 3
    if len(vals) != 3:
        return None
    if not all(_finite(v) and lo <= v <= hi for v in vals):
        return None
    return vals


def _per_cable(per, scalar, i: int, lo: float = 0.0):
    """逐缆取值：给了 `per`（3 元组）就用它，否则退回标量。内部小工具。"""
    if per is None:
        return scalar
    try:
        return float(per[i])
    except (TypeError, IndexError, ValueError):
        return scalar


def sine_target_step(
    base, amp: float, hz: float, phase_rad: float, t: float, signs, lo: float, hi: float
) -> list:
    """在基值上叠加正弦目标，按逐路方向和上下界裁剪。输入无效时返回空列表。"""
    if not all(_finite(v) for v in (amp, hz, phase_rad, t, lo, hi)):
        return []
    try:
        n = len(base)
        sg = [float(v) for v in signs]
    except (TypeError, ValueError):
        return []
    if n == 0 or len(sg) != n:
        return []
    s = math.sin(2.0 * math.pi * max(0.0, hz) * t + phase_rad)
    a = abs(amp)
    out = []
    for i in range(n):
        if not _finite(base[i]):
            return []
        v = float(base[i]) + (1.0 if sg[i] >= 0 else -1.0) * a * s
        v = max(lo, min(max(lo, hi), v))
        out.append(v)
    return out


def tau_trim_step(
    e_tau: float,
    integ: float,
    ki: float,
    dt: float,
    cap: float,
    deadband: float = 0.005,
    leak: float = 0.1,
    freeze: bool = False,
) -> tuple:
    """按力矩误差积分并限幅，返回下一拍积分值和修正量（N·m）。

    冻结或误差落入死区时只衰减已有偏置。禁用增益时清零。
    """
    if (
        not (_finite(e_tau) and _finite(integ) and _finite(ki) and _finite(dt) and _finite(cap))
        or dt <= 0.0
    ):
        return integ, integ
    if ki <= 0.0:
        return 0.0, 0.0
    v = integ
    if leak > 0.0:
        v *= max(0.0, 1.0 - leak * dt)  # 总是漏：偏置不会永久留在命令里
    if not freeze and abs(e_tau) > max(0.0, deadband):
        v += ki * e_tau * dt  # 死区外才积分（噪声不积）
    if cap > 0.0:
        v = max(-cap, min(cap, v))
    return v, v


#

# 关节空间解耦力矩律（论文式，唯一版本）
#


class WristForceV2Params:
    """力矩目标、当前几何和逐缆内环参数。trim_sign 为正表示计数增大时收绳。"""

    __slots__ = (
        "tau_d",
        "preload_n",
        "kp",
        "ki",
        "kp_inner",
        "ki_inner",
        "trim_sign",
        "max_trim",
        "max_step",
        "f_max",
        "f_min",
        "deadband",
        "r_m",
        "null_dir",
        "i_term_lim",
        "kp3",
        "ki3",
        "max_step3",
        "i_term_lim3",
        "kd",
        "kd3",
        "reverse_reset_n",
        "ff_length",
        "ff_length_ref",
        "k_ff",
        "ff_gain",
    )

    def __init__(
        self,
        tau_d,
        preload_n: float,
        kp: float,
        ki: float,
        trim_sign,
        max_trim: float,
        f_max: float,
        f_min: float,
        deadband: float,
        r_m,
        null_dir,
        max_step: float = 5.0,
        kp_inner: float = None,
        ki_inner: float = None,
        i_term_lim: float = None,
        *,
        kp3=None,
        ki3=None,
        max_step3=None,
        i_term_lim3=None,
        kd: float = 0.0,
        kd3=None,
        reverse_reset_n: float = 0.0,
        ff_length=None,
        ff_length_ref=None,
        k_ff=None,
        ff_gain=1.0,
    ):
        if (
            not isinstance(tau_d, (list, tuple))
            or len(tau_d) != 2
            or not all(_finite(v) for v in tau_d)
        ):
            raise ValueError("tau_d 需为长度 2 的有限数组 [N·m]")
        if kp_inner is None or ki_inner is None:
            raise ValueError("内环增益：kp_inner/ki_inner 必须同时给出")
        for name, v in (("kp_inner", kp_inner), ("ki_inner", ki_inner)):
            if not _finite(v) or v < 0.0:
                raise ValueError(f"{name} 需为非负有限数")
        # 未显式给 i_term_lim → 用全局钳制常量；常量关闭时退回 max_trim（旧行为）
        if i_term_lim is None:
            i_term_lim = tension_i_term_lim_counts() or float(max_trim)
        # 公共字段（trim_sign/max_trim/max_step/f_max/deadband/i_term_lim/kp/ki）
        (kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim) = _check_common(
            kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim
        )
        if not _finite(f_min) or f_min < 0.0:
            raise ValueError("f_min 需为非负有限数")
        if not _finite(preload_n) or preload_n < 0.0:
            raise ValueError("preload_n 需为非负有限数")
        if f_min >= f_max:
            raise ValueError("需 f_min < f_max")
        self.tau_d = [float(v) for v in tau_d]
        self.preload_n = float(preload_n)
        self.kp, self.ki = kp, ki
        self.kp_inner, self.ki_inner = float(kp_inner), float(ki_inner)
        self.trim_sign = trim_sign
        self.max_trim, self.max_step = max_trim, max_step
        self.f_max, self.f_min = f_max, float(f_min)
        self.deadband = deadband
        self.r_m = r_m  # 2×3 list，不拷贝（调用方保证一致性）
        self.null_dir = null_dir  # 3 tuple | None
        self.i_term_lim = float(i_term_lim)
        if not _finite(kd) or kd < 0.0:
            raise ValueError("kd 需为非负有限数 [s]")
        self.kd = float(kd) if _finite(kd) and kd >= 0.0 else 0.0
        for nm, v in (
            ("kp3", kp3),
            ("ki3", ki3),
            ("max_step3", max_step3),
            ("i_term_lim3", i_term_lim3),
            ("kd3", kd3),
        ):
            if v is None:
                setattr(self, nm, None)
                continue
            if (
                not isinstance(v, (list, tuple))
                or len(v) != 3
                or not all(_finite(x) and x >= 0.0 for x in v)
            ):
                raise ValueError(f"{nm} 需为长度 3 的非负有限数组")
            setattr(self, nm, [float(x) for x in v])
        self.reverse_reset_n = _check_reverse_reset(reverse_reset_n)
        self.ff_length = ff_length
        self.ff_length_ref = ff_length_ref
        # 收放系数 [counts/m]，带符号（`calib.k_counts_per_m`）。前馈必须用它，
        # 不能用 trim_sign（那个只有 ±1，是方向不是幅值）。
        self.k_ff = k_ff
        # 前馈系数 0~1（0 = 关闭；1 = 按模型全额补偿）。模型可信才给 1。
        self.ff_gain = float(ff_gain) if _finite(ff_gain) else 0.0


class IncrPiState:
    """每条绳独立保存积分、误差、微分滤波、小数余量和诊断分量。"""

    __slots__ = (
        "integ",
        "resid",
        "e_prev",
        "d_filt",
        "e_side",
        "p_counts",
        "i_counts",
        "d_counts",
        "ff_counts",
        "tgt_prev",
        "saturated",
        "integ_before",
    )

    def __init__(self) -> None:
        self.integ = [0.0, 0.0, 0.0]
        self.resid = [0.0, 0.0, 0.0]
        self.e_prev = [0.0, 0.0, 0.0]
        self.d_filt = [0.0, 0.0, 0.0]
        self.e_side = [0, 0, 0]
        self.p_counts = [0.0, 0.0, 0.0]
        self.i_counts = [0.0, 0.0, 0.0]
        self.d_counts = [0.0, 0.0, 0.0]
        self.ff_counts = [0.0, 0.0, 0.0]
        self.tgt_prev = None
        self.saturated = [False] * 3
        self.integ_before = [0.0] * 3

    def apply_travel_limit(self, cable, excess_counts, trim_sign):
        """在电机坐标判断行程限幅是否禁止本次积分增长。"""
        if excess_counts:
            self.saturated[cable] = True
            if (self.integ[cable] - self.integ_before[cable]) * trim_sign * excess_counts > 0:
                self.integ[cable] = self.integ_before[cable]
            self.resid[cable] = 0.0

    def reset(self) -> None:
        self.__init__()


# 兼容别名（scope 与测试按这些名字导入）
WristTensionState = IncrPiState
WristForceV2State = IncrPiState


def wrist_force_v2_step(
    p: WristForceV2Params,
    state: WristForceV2State,
    f_n,
    age_ms: float,
    dt: float,
    tda_solver,
    *,
    use_length_ff=True,
) -> tuple:
    """调用分配器求三缆目标，再用张力误差算有符号步长（counts）。

    返回步长、标志和力矩实现比例 α。步长为 None 时禁止下发。
    """
    f_n, flags = _sample_prelude(f_n, age_ms, dt, p.f_max)
    if f_n is None:
        return None, flags, math.nan

    # 慢积分修正由上层完成。此处只负责分配和内环。
    f_d, tda_flags, alpha = tda_solver(
        p.r_m, p.null_dir, p.tau_d[0], p.tau_d[1], p.preload_n, p.f_min, p.f_max
    )
    if f_d is None:
        return None, tda_flags | FORCE_TDA_INFEASIBLE, math.nan

    ff = [0.0, 0.0, 0.0]
    if use_length_ff and p.ff_length is not None and p.ff_length_ref is not None:
        # k 与 trim_sign 满足 sign(trim_sign) = −sign(k)，但幅值不同：
        # k 是 counts/m，trim_sign 只有 ±1。这里必须用 k（由调用方放进 p.k_ff）。
        ff = length_ff_counts(p.k_ff, p.ff_length, p.ff_length_ref, gain=p.ff_gain)
    trim = [0.0, 0.0, 0.0]
    for i in range(3):
        f_err = f_d[i] - f_n[i]
        ms_i = _per_cable(p.max_step3, p.max_step, i)
        step = wrist_tension_cable_step(
            state,
            i,
            f_err,
            kp=_per_cable(p.kp3, p.kp_inner, i),
            ki=_per_cable(p.ki3, p.ki_inner, i),
            kd=_per_cable(p.kd3, p.kd, i),
            dt=dt,
            max_step=ms_i,
            deadband=0.0,
            i_term_lim=_per_cable(p.i_term_lim3, p.i_term_lim, i),
            reverse_reset_n=p.reverse_reset_n,
        )
        # 前馈在电机 counts 域叠加（`k·ΔL` 本身就是电机增量，与 trim_sign 无关）。
        # 它不进 `_incr_step`：那里 `step` 会被 max_step 夹、还要乘 trim_sign，
        # 而绳长补偿是"必须走到"的几何量，不该被张力环的限幅截断 ——
        # 截断它等于让绳长对不上，力控永远补不回来。限幅由调用方的
        # `max_trim`（相对起点的累计行程）兜底。
        state.ff_counts[i] = ff[i]
        trim[i] = p.trim_sign[i] * step + ff[i]
    return trim, FORCE_OK, alpha


#

# 模式二：张力控制（每缆独立张力闭环；增量式 PI，无前馈）
#


class WristTensionParams:
    """逐缆张力目标、PID 增益、死区和限幅。张力为 N，位置为 counts。"""

    __slots__ = (
        "f_target",
        "kp",
        "ki",
        "trim_sign",
        "max_trim",
        "max_step",
        "f_max",
        "deadband",
        "i_term_lim",
        "kp3",
        "ki3",
        "max_step3",
        "i_term_lim3",
        "kd",
        "kd3",
        "reverse_reset_n",
        "kp_neg",
        "ki_neg",
        "kp3_neg",
        "ki3_neg",
        "ff_gain",
    )

    def __init__(
        self,
        f_target,
        kp: float,
        ki: float,
        trim_sign,
        max_trim: float,
        f_max: float,
        deadband: float,
        max_step: float = 5.0,
        i_term_lim: float = None,
        *,
        kp3=None,
        ki3=None,
        max_step3=None,
        i_term_lim3=None,
        kd: float = 0.0,
        kd3=None,
        reverse_reset_n: float = 0.0,
        kp_neg: float = None,
        ki_neg: float = None,
        kp3_neg=None,
        ki3_neg=None,
        ff_gain: float = 0.0,
    ):
        if (
            not isinstance(f_target, (list, tuple))
            or len(f_target) != 3
            or not all(_finite(v) and v >= 0.0 for v in f_target)
        ):
            raise ValueError("f_target 需为长度 3 的非负有限数组 [N]")
        if i_term_lim is None:
            i_term_lim = tension_i_term_lim_counts() or float(max_trim)
        (kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim) = _check_common(
            kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim
        )
        self.f_target = [float(v) for v in f_target]
        self.kp, self.ki = kp, ki
        self.trim_sign = trim_sign
        self.max_trim, self.f_max = max_trim, f_max
        self.max_step = max_step
        self.deadband = deadband
        self.i_term_lim = i_term_lim
        # 误差微分 D 的增益 kd [s]（标准 PID 的 D，0 = 纯 PI）
        if not _finite(kd) or kd < 0.0:
            raise ValueError("kd 需为非负有限数 [s]")
        self.kd = float(kd) if _finite(kd) and kd >= 0.0 else 0.0
        # 逐缆覆盖：长度必须 3 且非负有限；给了非法值直接拒绝（不静默忽略）
        for nm, v in (
            ("kp3", kp3),
            ("ki3", ki3),
            ("max_step3", max_step3),
            ("i_term_lim3", i_term_lim3),
            ("kd3", kd3),
        ):
            if v is None:
                setattr(self, nm, None)
                continue
            if (
                not isinstance(v, (list, tuple))
                or len(v) != 3
                or not all(_finite(x) and x >= 0.0 for x in v)
            ):
                raise ValueError(f"{nm} 需为长度 3 的非负有限数组")
            setattr(self, nm, [float(x) for x in v])
        self.reverse_reset_n = _check_reverse_reset(reverse_reset_n)
        for nm, v in (("kp3_neg", kp3_neg), ("ki3_neg", ki3_neg)):
            if v is None:
                setattr(self, nm, None)
                continue
            if (
                not isinstance(v, (list, tuple))
                or len(v) != 3
                or not all(_finite(x) and x >= 0.0 for x in v)
            ):
                raise ValueError(f"{nm} 需为长度 3 的非负有限数组")
            setattr(self, nm, [float(x) for x in v])
        self.kp_neg = None if kp_neg is None else _check_pos(kp_neg, "kp_neg")
        self.ki_neg = None if ki_neg is None else _check_pos(ki_neg, "ki_neg")
        self.ff_gain = _check_pos(ff_gain, "ff_gain")


# 张力环状态类见上面的 `IncrPiState`（三个力控模式共用）。


def _check_pos(v, name: str) -> float:
    """非负有限数校验（放绳方向增益用）。"""
    if not _finite(v) or v < 0.0:
        raise ValueError(f"{name} 需为非负有限数")
    return float(v)


def _check_reverse_reset(v) -> float:
    """换向清积分门槛校验：非负有限；0 = 关闭。"""
    if not _finite(v) or v < 0.0:
        raise ValueError("reverse_reset_n 需为非负有限数 [N]")
    return float(v)


def reverse_reset_integ(side: int, e: float, margin_n: float) -> tuple:
    """记录误差位于门槛的哪一侧。穿过另一侧门槛才请求清积分，门槛内保持记忆。"""
    if margin_n <= 0.0:
        return 0, False
    if e > margin_n:
        new_side = 1
    elif e < -margin_n:
        new_side = -1
    else:
        new_side = side  # 门槛内：保持记忆
    reset = new_side != side and side != 0  # 明确换边才清
    return new_side, reset


def wrist_tension_cable_step(
    state: WristTensionState,
    cable: int,
    error_n: float,
    *,
    kp: float,
    ki: float,
    dt: float,
    max_step: float,
    i_term_lim: float,
    deadband: float = 0.05,
    kd: float = 0.0,
    reverse_reset_n: float = 0.0,
    ff_counts: float = 0.0,
) -> int:
    """计算单缆 PID 步长。正值表示收绳，调用方根据标定换成真实电机方向。"""
    error = 0.0 if abs(error_n) <= deadband else error_n
    if reverse_reset_n > 0.0:
        state.e_side[cable], _rst = reverse_reset_integ(state.e_side[cable], error, reverse_reset_n)
        if _rst:
            state.integ[cable] = 0.0
    d_e, state.d_filt[cable] = tension_d_err_counts(
        kd, error, state.e_prev[cable], dt, max_step, state.d_filt[cable]
    )
    state.e_prev[cable] = error
    # 本拍输出分解（只供 UI 观测，不参与控制）。与 `_incr_step` 的 ①② 步同式：
    #   I = clamp(ki·clamp(∫e, ±i_term_lim/ki), ±i_term_lim)
    lim_state = (i_term_lim / ki) if ki > 0.0 else 0.0
    integ_now = max(-lim_state, min(lim_state, state.integ[cable]))
    state.p_counts[cable] = kp * error
    state.i_counts[cable] = max(-i_term_lim, min(i_term_lim, ki * integ_now))
    state.d_counts[cable] = d_e
    state.ff_counts[cable] = ff_counts
    state.integ_before[cable] = integ_now
    raw = state.p_counts[cable] + state.i_counts[cable] + d_e + ff_counts
    state.saturated[cable] = abs(raw) >= max_step
    state.integ[cable], state.resid[cable], step = _incr_step(
        error,
        state.integ[cable],
        state.resid[cable],
        kp,
        ki,
        dt,
        max_step,
        i_term_lim,
        d_e,
        ff_counts,
    )
    return step


def wrist_tension_step(
    p: WristTensionParams, state: WristTensionState, f_n, age_ms: float, dt: float
) -> tuple:
    """检查三路样本并分别计算张力步长，返回有符号位置增量与标志。无效时不下发。"""
    f_n, flags = _sample_prelude(f_n, age_ms, dt, p.f_max)
    if f_n is None:
        return None, flags
    trim = [0.0, 0.0, 0.0]
    for i in range(3):
        ms_i = _per_cable(p.max_step3, p.max_step, i)
        err_i = p.f_target[i] - f_n[i]
        if err_i < 0.0 and (p.kp3_neg is not None or p.kp_neg is not None):
            kp_i = (
                p.kp3_neg[i]
                if p.kp3_neg is not None
                else (p.kp_neg if p.kp_neg is not None else p.kp)
            )
            ki_i = (
                p.ki3_neg[i]
                if p.ki3_neg is not None
                else (p.ki_neg if p.ki_neg is not None else p.ki)
            )
        else:
            kp_i = _per_cable(p.kp3, p.kp, i)
            ki_i = _per_cable(p.ki3, p.ki, i)
        # 速度前馈：目标这一拍变了多少 N → 提前给对应 counts
        ff_i = 0.0
        if p.ff_gain > 0.0 and state.tgt_prev is not None:
            ff_i = p.ff_gain * (p.f_target[i] - state.tgt_prev[i])
        # 误差微分 D 在 `wrist_tension_cable_step` 里算（那里才有 f_err）
        step = wrist_tension_cable_step(
            state,
            i,
            err_i,
            kp=kp_i,
            ki=ki_i,
            dt=dt,
            max_step=ms_i,
            i_term_lim=_per_cable(p.i_term_lim3, p.i_term_lim, i),
            deadband=p.deadband,
            kd=_per_cable(p.kd3, p.kd, i),
            reverse_reset_n=p.reverse_reset_n,
            ff_counts=ff_i,
        )
        trim[i] = p.trim_sign[i] * step
    state.tgt_prev = list(p.f_target)
    return trim, FORCE_OK


#

# 模式三：张紧控制（零空间预紧单旋钮，力矩守恒）
#


class WristTightParams:
    """沿正零空间方向分配预紧量，并检查三缆张力范围与预紧上下界。"""

    __slots__ = (
        "t_target",
        "kp",
        "ki",
        "trim_sign",
        "max_trim",
        "max_step",
        "f_max",
        "f_min",
        "deadband",
        "null_dir",
        "i_term_lim",
    )

    def __init__(
        self,
        t_target: float,
        kp: float,
        ki: float,
        trim_sign,
        max_trim: float,
        f_max: float,
        deadband: float,
        null_dir,
        max_step: float = 5.0,
        f_min: float = 0.0,
        i_term_lim: float = None,
    ):
        if not _finite(t_target) or t_target < 0.0:
            raise ValueError("t_target 需为非负有限数 [N]")
        if i_term_lim is None:
            i_term_lim = tension_i_term_lim_counts() or float(max_trim)
        (kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim) = _check_common(
            kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim
        )
        if not _finite(f_min) or f_min < 0.0 or f_min >= f_max:
            raise ValueError("f_min 需为 0（禁用）或 [0, f_max)")
        if null_dir is not None and (not isinstance(null_dir, (list, tuple)) or len(null_dir) != 3):
            raise ValueError("null_dir 需为长度 3 数组或 None")
        self.t_target = float(t_target)
        self.kp, self.ki = kp, ki
        self.trim_sign = trim_sign
        self.max_trim, self.max_step = max_trim, max_step
        self.f_max = f_max
        self.f_min = float(f_min)
        self.deadband = deadband
        self.null_dir = null_dir
        self.i_term_lim = i_term_lim

"""三缆几何速度到位置领先量的换算。纯计算，实机和离线仿真共用。"""

from dataclasses import dataclass
from math import expm1, floor, inf, isfinite

ZERO = (0.0, 0.0, 0.0)
# 与 RateFilter 的采样区间一致。超窗只撤销前馈，硬故障由反馈门禁处理。
MIN_DT = 0.002
MAX_DT = 0.050
MAX_SKEW = 0.010


@dataclass(frozen=True)
class LeadModel:
    gain_s: float  # 一阶响应增益 s^-1，必须显式标定
    speed_cps: float  # 三机共用、负载下可用的保守速度
    reserve: float = 0.2  # 给 PI 保留的领先量占比
    filter_s: float = 0.02

    def __post_init__(self):
        if not (
            isfinite(self.gain_s)
            and self.gain_s > 0
            and isfinite(self.speed_cps)
            and self.speed_cps > 0
            and 0 <= self.reserve < 1
            and 0 <= self.filter_s <= 1
        ):
            raise ValueError("前馈响应增益、可用速度、PI 预留或滤波时间非法")

    def seconds(self, period):
        """按预期命令保持周期换算，不把编码器间隔或串口延迟当成保持周期。"""
        if not MIN_DT <= period <= MAX_DT:
            raise ValueError("控制周期超出前馈模型范围")
        return period / -expm1(-self.gain_s * period)


@dataclass(frozen=True)
class MotionSample:
    delta_m: tuple = ZERO
    velocity: tuple = ZERO  # 电机 counts/s，已含各自卷筒符号
    dt: float = 0.0
    valid: bool = False


class LengthRate:
    """独立的观测状态，只消费两轴都更新的样本。过期数据不积欠位移。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.stamps = None
        self.lengths = None
        self.velocity = None

    def sample(self, stamps, now, lengths, counts_per_m, filter_s, *, feedback_at=()):
        if (
            len(stamps) != 2
            or len(lengths) != 3
            or len(counts_per_m) != 3
            or not all(isfinite(x) for x in (*lengths, *counts_per_m))
            or not all(0 <= now - x <= MAX_DT for x in (*stamps, *feedback_at))
            or abs(stamps[0] - stamps[1]) > MAX_SKEW
        ):
            self.reset()
            return MotionSample()
        if self.stamps is not None:
            if any(a < b for a, b in zip(stamps, self.stamps)):
                self.reset()
            elif any(a == b for a, b in zip(stamps, self.stamps)):
                return MotionSample()
        old, prev = self.stamps, self.lengths
        self.stamps, self.lengths = tuple(stamps), tuple(lengths)
        if old is None:
            return MotionSample()
        dt = min(stamps) - min(old)
        if not MIN_DT <= dt <= MAX_DT:
            self.velocity = None
            return MotionSample()
        delta = tuple(x - y for x, y in zip(lengths, prev))
        raw = tuple(c * dl / dt for c, dl in zip(counts_per_m, delta))
        # 静止和换向时丢弃上一方向的拖尾，避免发出反向补偿。
        weight = dt / (dt + filter_s)
        self.velocity = tuple(
            v if v * last <= 0 else last + weight * (v - last)
            for v, last in zip(raw, self.velocity or ZERO)
        )
        return MotionSample(delta, self.velocity, dt, True)


@dataclass(frozen=True)
class LeadResult:
    step: tuple  # 最终整数 counts，含 PI
    pi: tuple  # 实际获配 PI，电机坐标
    requested: tuple  # 几何前馈请求，未缩放
    gamma: float
    limited: tuple  # 哪路限制了几何前馈
    speed_limited: tuple
    tension_limited: tuple

    @property
    def ff(self):
        return tuple(v - p for v, p in zip(self.step, self.pi))


def coordinate_lead(
    model,
    period,
    velocity,
    beta,
    pi,
    limits,
    lower,
    upper,
    *,
    coordinated=True,
    tension_bounds=None,
):
    """在位置域分配一步。lower/upper 已换算到相对实测位置的行程。
    先分配 PI，再按共同系数缩放几何前馈。coordinated=False 仅用于离线对照。
    """
    if not 0 <= beta <= 1:
        raise ValueError("三缆前馈输入非法")
    factor = model.seconds(period)
    # 以保持区间起点的最大瞬时速度 g·lead 限制，不只约束平均速度。
    cap = floor(model.speed_cps / model.gain_s)
    return allocate_position_step(
        tuple(beta * v * factor for v in velocity),
        pi,
        limits,
        lower,
        upper,
        reserve=model.reserve,
        total_cap=cap,
        coordinated=coordinated,
        tension_bounds=tension_bounds,
    )


def allocate_position_step(
    requested,
    pi,
    limits,
    lower,
    upper,
    *,
    reserve=0.2,
    total_cap=inf,
    ff_cap=inf,
    coordinated=True,
    tension_bounds=None,
):
    """在电机 counts 域先分配 PI。total_cap 约束合成量，ff_cap 只约束附加量。"""
    if (
        not 0 <= reserve < 1
        or not total_cap >= 0
        or not ff_cap >= 0
        or not all(len(v) == 3 for v in (requested, pi, limits, lower, upper))
    ):
        raise ValueError("三缆前馈输入非法")
    applied, scales, speed_limited, guarded = [], [], [], []
    for i, (ff, p, limit, lo, hi) in enumerate(zip(requested, pi, limits, lower, upper)):
        if not (all(isfinite(x) for x in (ff, p, limit, lo, hi)) and lo <= 0 <= hi and limit > 0):
            raise ValueError("位置超界或前馈数据异常")
        bound = floor(min(limit, total_cap))
        lo, hi = max(lo, -bound), min(hi, bound)
        # 张力贴边时禁止继续向危险方向运动，包含遗留的积分。
        blocked = False
        if tension_bounds is not None:
            measured, minimum, maximum, tighten_sign = tension_bounds
            sign = tighten_sign[i]
            if measured[i] <= minimum or measured[i] >= maximum:
                allowed_sign = sign if measured[i] <= minimum else -sign
                blocked = p * allowed_sign < 0 or (p + ff) * allowed_sign < 0
                if allowed_sign > 0:
                    lo = 0
                else:
                    hi = 0
        guarded.append(blocked)
        base = int(max(lo, min(hi, p)))
        room = hi - base if ff > 0 else base - lo
        room = floor(min(room, (1 - reserve) * bound, ff_cap))
        applied.append(base)
        scales.append(min(1.0, room / abs(ff)) if ff else 1.0)
        speed_limited.append(abs(p + ff) > total_cap or abs(p) > total_cap or abs(ff) > ff_cap)
    gamma = min(scales)
    step = tuple(
        p + round(f * (gamma if coordinated else g)) for p, f, g in zip(applied, requested, scales)
    )
    return LeadResult(
        step,
        tuple(applied),
        tuple(requested),
        gamma,
        tuple(g < 1 for g in scales),
        tuple(speed_limited),
        tuple(guarded),
    )


def tracking_errors(r_ui, null, measured, target):
    """同一拍、同一姿态的张力误差，分解为共同张力 N 和两轴力矩 N·m。"""
    error = tuple(x - d for x, d in zip(measured, target))
    return tuple(sum(a * b for a, b in zip(row, error)) for row in (null, *r_ui))

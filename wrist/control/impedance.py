"""阻抗外环。界面角度与角速度换成弧度单位后计算 K·e + D·ė + τ_ff。

输出仍按界面方向表示。运行层在力矩分配前统一换到模型坐标，避免重复翻转。
"""

from __future__ import annotations

import math

ROLL = 0
PITCH = 1

IMP_OK = 0
IMP_NO_TARGET = 1 << 0  # 目标角非法（NaN/Inf）
IMP_TAU_CLAMPED = 1 << 1  # 输出力矩被 tau_*_max 钳制


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and math.isfinite(v)


def gravity_tau_sine(amp_roll, amp_pitch, roll_deg, pitch_deg):
    """按两轴的 90° 幅值和当前角度计算重力补偿。两项幅值为零时关闭。"""
    d2r = math.pi / 180.0
    ar = float(amp_roll) if _finite(amp_roll) else 0.0
    ap = float(amp_pitch) if _finite(amp_pitch) else 0.0
    qr = float(roll_deg) if _finite(roll_deg) else 0.0
    qp = float(pitch_deg) if _finite(pitch_deg) else 0.0
    cr = math.cos(qr * d2r)
    return (-ar * math.sin(qr * d2r), -ap * math.sin(qp * d2r) * cr)


class WristImpedanceParams:
    """阻抗外环参数（2 自由度：roll / pitch）。

    与力控其它 params 类同款约定：构造即校验，非法直接 ValueError，
    避免"参数坏了一半"跑到 100 Hz 环里。
    """

    __slots__ = (
        "k_roll",
        "k_pitch",
        "d_roll",
        "d_pitch",
        "tau_ff",
        "tau_r_max",
        "tau_p_max",
        "deadband_deg",
    )

    def __init__(
        self,
        k_roll: float,
        k_pitch: float,
        d_roll: float = 0.0,
        d_pitch: float = 0.0,
        tau_ff=(0.0, 0.0),
        tau_r_max: float = 0.0,
        tau_p_max: float = 0.0,
        deadband_deg: float = 0.0,
    ):
        for name, v in (
            ("k_roll", k_roll),
            ("k_pitch", k_pitch),
            ("d_roll", d_roll),
            ("d_pitch", d_pitch),
        ):
            if not _finite(v) or v < 0.0:
                raise ValueError(f"{name} 需为非负有限数")
        if (
            not isinstance(tau_ff, (list, tuple))
            or len(tau_ff) != 2
            or not all(_finite(v) for v in tau_ff)
        ):
            raise ValueError("tau_ff 需为长度 2 的有限数组 [N·m]")
        for name, v in (("tau_r_max", tau_r_max), ("tau_p_max", tau_p_max)):
            if not _finite(v) or v < 0.0:
                raise ValueError(f"{name} 需为非负有限数")
        if not _finite(deadband_deg) or deadband_deg < 0.0:
            raise ValueError("deadband_deg 需为非负有限数")
        self.k_roll = float(k_roll)
        self.k_pitch = float(k_pitch)
        self.d_roll = float(d_roll)
        self.d_pitch = float(d_pitch)
        self.tau_ff = (float(tau_ff[0]), float(tau_ff[1]))
        self.tau_r_max = float(tau_r_max)
        self.tau_p_max = float(tau_p_max)
        self.deadband_deg = float(deadband_deg)


class RateFilter:
    """角度解绕后差分，再限速并低通。过长间隔后重新初始化，避免尖峰。"""

    __slots__ = ("tau_s", "max_dps", "dt_min", "dt_max", "_prev", "_prev_t", "_rate")

    def __init__(
        self,
        tau_s: float = 0.03,
        max_dps: float = 500.0,
        dt_min: float = 0.002,
        dt_max: float = 0.05,
    ):
        if not _finite(tau_s) or tau_s < 0.0:
            raise ValueError("tau_s 需为非负有限数 [s]")
        if not _finite(max_dps) or max_dps <= 0.0:
            raise ValueError("max_dps 需为正有限数 [deg/s]")
        if not (_finite(dt_min) and _finite(dt_max)) or not (0.0 < dt_min < dt_max):
            raise ValueError("需要 0 < dt_min < dt_max")
        self.tau_s = float(tau_s)
        self.max_dps = float(max_dps)
        self.dt_min = float(dt_min)
        self.dt_max = float(dt_max)
        self.reset()

    def reset(self) -> None:
        """清空基准与滤波状态（下一次 `update` 只记基准、输出 0）。"""
        self._prev = None
        self._prev_t = None
        self._rate = [0.0, 0.0]

    def update(self, roll_deg: float, pitch_deg: float, now_s: float) -> tuple:
        """喂一拍角度，返回这一拍的角速度 `(droll, dpitch)` [deg/s]。

        Args:
            roll_deg, pitch_deg: 当前实测角（与调用方同一口径，本类不做换号）
            now_s: 单调时基（`time.perf_counter()`）。用调用方给的时刻，
                   而不是内部取时，便于单测与跨线程一致。

        Returns:
            (droll_dps, dpitch_dps)。重复或倒序的帧保留上次估计，其余无效间隔输出零。
        """
        if not (_finite(roll_deg) and _finite(pitch_deg) and _finite(now_s)):
            return 0.0, 0.0
        prev, prev_t = self._prev, self._prev_t
        if prev_t is not None and now_s <= prev_t:
            return tuple(self._rate)
        self._prev = (float(roll_deg), float(pitch_deg))
        self._prev_t = float(now_s)
        if prev is None or prev_t is None:
            return 0.0, 0.0
        dt = float(now_s) - prev_t
        if not (self.dt_min <= dt <= self.dt_max):
            # 首拍/停顿/卡顿：不做差分（大间隔会被当成巨大速度）
            self._rate = [0.0, 0.0]
            return 0.0, 0.0
        lim = self.max_dps
        raw_r = ((float(roll_deg) - prev[0] + 180.0) % 360.0 - 180.0) / dt
        raw_p = ((float(pitch_deg) - prev[1] + 180.0) % 360.0 - 180.0) / dt
        raw_r = max(-lim, min(lim, raw_r))
        raw_p = max(-lim, min(lim, raw_p))
        a = dt / (self.tau_s + dt) if self.tau_s > 0.0 else 1.0
        self._rate[0] += (raw_r - self._rate[0]) * a
        self._rate[1] += (raw_p - self._rate[1]) * a
        return self._rate[0], self._rate[1]


def wrist_impedance_torque(
    p: WristImpedanceParams,
    roll_deg: float,
    pitch_deg: float,
    roll_tgt_deg: float,
    pitch_tgt_deg: float,
    droll_dps: float = 0.0,
    dpitch_dps: float = 0.0,
) -> tuple:
    """计算界面方向的弹簧、阻尼和前馈力矩，逐轴限幅。

    角度误差用度，速度传入目标减实测的差值（度/秒）。返回两轴力矩（N·m）与标志。
    """
    for v in (roll_deg, pitch_deg, roll_tgt_deg, pitch_tgt_deg, droll_dps, dpitch_dps):
        if not _finite(v):
            return math.nan, math.nan, IMP_NO_TARGET

    db = p.deadband_deg
    e_r = roll_tgt_deg - roll_deg
    e_p = pitch_tgt_deg - pitch_deg
    if abs(e_r) <= db:
        e_r = 0.0
    if abs(e_p) <= db:
        e_p = 0.0

    deg2rad = math.pi / 180.0
    # K 项：刚度（N·m/rad × rad）。D 项：阻尼（N·m/(rad/s) × rad/s）。
    # 用 deg→rad 转换而不是把 K 改成 N·m/deg，是为了让 K 的数值等价论文口径。
    tau_r = p.k_roll * e_r * deg2rad + p.d_roll * droll_dps * deg2rad + p.tau_ff[ROLL]
    tau_p = p.k_pitch * e_p * deg2rad + p.d_pitch * dpitch_dps * deg2rad + p.tau_ff[PITCH]

    flags = IMP_OK
    if p.tau_r_max > 0.0 and abs(tau_r) > p.tau_r_max:
        tau_r = math.copysign(p.tau_r_max, tau_r)
        flags |= IMP_TAU_CLAMPED
    if p.tau_p_max > 0.0 and abs(tau_p) > p.tau_p_max:
        tau_p = math.copysign(p.tau_p_max, tau_p)
        flags |= IMP_TAU_CLAMPED
    return tau_r, tau_p, flags

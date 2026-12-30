"""力矩和阻抗逐拍记录。所有时刻相对同一轮主机单调时钟，单位秒。"""

from dataclasses import dataclass
from math import nan

from wrist.control.feedforward import ZERO, MotionSample

EMPTY = (nan,) * 3


@dataclass(slots=True)
class WriteRecord:
    """串口线程发布结果，导出时读取。成功仅表示完整写出。"""

    queued: float
    result: int = 1  # 1 排队，2 写出，-1 合并，-2 取消，-3 过期，-4 写失败
    written: float = nan


def _three(pattern):
    return tuple(pattern.format(i) for i in (1, 2, 3))


BASE_HEADER = (
    "mode",
    "roll_deg",
    "pitch_deg",
    "f1_N",
    "f2_N",
    "f3_N",
    "t_meas_N",
    "tau_r_mNm",
    "tau_p_mNm",
    "preload_N",
    "trim1_c",
    "trim2_c",
    "trim3_c",
    "dt_ms",
    "tension_age_ms",
    "encoder_age_ms",
    "abs_age_ms",
    "p4_age_ms",
    "request_r_mNm",
    "request_p_mNm",
    "allocated_r_mNm",
    "allocated_p_mNm",
    "alpha",
    "p1_c",
    "p2_c",
    "p3_c",
    "i1_c",
    "i2_c",
    "i3_c",
    "sat1",
    "sat2",
    "sat3",
    "impedance",
    "alpha_cap",
    "roll_on",
    "pitch_on",
)

EXTRA_HEADER = (
    "tick",
    "valid_step",
    "stop_requested",
    "roll_target_deg",
    "pitch_target_deg",
    "roll_dps",
    "pitch_dps",
    "t_target_N",
    "t_error_N",
    "tau_error_r_Nm",
    "tau_error_p_Nm",
    *_three("f{}_target_N"),
    "ff_mode",
    "ff_beta",
    "response_s_inv",
    "speed_cap_cps",
    "pi_reserve",
    "ff_gamma",
    "rate_valid",
    "rate_dt_ms",
    *_three("dl{}_mm"),
    *_three("geo{}_cps"),
    *_three("ff{}_requested_c"),
    *_three("ff{}_c"),
    *_three("pi{}_motor_c"),
    *_three("ff{}_limited"),
    *_three("speed{}_limited"),
    *_three("travel{}_limited"),
    *_three("tension{}_limited"),
    "enc16_raw",
    "enc17_raw",
    "enc16_rx_s",
    "enc17_rx_s",
    "tension_rx_s",
    "p4_rx_s",
    "pending_generation",
    "applied_generation",
    *(
        f"m{m}_{field}"
        for m in range(27, 30)
        for field in ("abs", "cmd", "speed", "abs_rx_s", "speed_rx_s")
    ),
    "abs_rx_seq",
    "enc_rx_seq",
    "abs_p4_ms",
    "enc_p4_ms",
    "tx_state",
    "queued_s",
    "written_s",
)


@dataclass(slots=True)
class Trace:
    values: tuple
    write: WriteRecord | None
    origin: float

    def export(self):
        if self.write is None:
            return (*self.values, 0, nan, nan)
        w = self.write
        return (*self.values, w.result, w.queued - self.origin, w.written - self.origin)


def capture(
    tick,
    origin,
    index,
    *,
    stopped=False,
    targets=None,
    angles=(nan, nan),
    rates=(nan, nan),
    tension=EMPTY,
    preload=nan,
    errors=EMPTY,
    beta=0.0,
    ff=EMPTY,
    pi=EMPTY,
):
    fb = tick.feedback
    model = getattr(tick, "lead_model", None)
    lead = getattr(tick, "lead", None)
    motion = getattr(tick, "motion", MotionSample())
    motors = []
    for i, (ts, x) in enumerate(fb.motor):
        speed_ts, speed = fb.speed[i] if fb.speed else (nan, nan)
        cmd = targets.get(27 + i) if targets is not None else None
        motors.extend((x, nan if cmd is None else cmd, speed, ts - origin, speed_ts - origin))
    status = fb.status or {}
    mode = 2 if model else int(beta > 0)
    values = (
        index,
        int(targets is not None),
        int(stopped),
        *angles,
        *rates,
        preload,
        *errors,
        *tension,
        mode,
        beta,
        model.gain_s if model else nan,
        model.speed_cps if model else nan,
        model.reserve if model else nan,
        lead.gamma if lead else (1.0 if targets is not None else nan),
        int(motion.valid),
        motion.dt * 1000,
        *(x * 1000 for x in motion.delta_m),
        *motion.velocity,
        *(lead.requested if lead else ff),
        *ff,
        *pi,
        *(lead.limited if lead else ZERO),
        *(lead.speed_limited if lead else EMPTY),
        *getattr(tick, "travel_limited", EMPTY),
        *(lead.tension_limited if lead else ZERO),
        *(x[1] for x in fb.encoder),
        *(x[0] - origin for x in fb.encoder),
        fb.tension[0] - origin if fb.tension else nan,
        fb.status_at - origin,
        *(
            status.get(k) if status.get(k) is not None else nan
            for k in ("pending_generation", "applied_generation")
        ),
        *motors,
        fb.abs_seq,
        fb.enc_seq,
        nan if fb.abs_p4_ms is None else fb.abs_p4_ms,
        nan if fb.enc_p4_ms is None else fb.enc_p4_ms,
    )
    return Trace(values, getattr(getattr(tick, "ticket", None), "record", None), origin)

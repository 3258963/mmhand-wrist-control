"""位置式三绳前馈离线对照。python -m tools.wrist_feedforward_sim [--csv <新文件>]

所有时延、刚度、驱动及惯量均为假设。周期 10 ms，动力学步长 1 ms。
A 关闭，B 原绳长增量，C 响应换算后逐路限幅（只用于仿真），D 响应换算后共同限幅。
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass

from wrist.control.allocation import allocation_step
from wrist.control.feedforward import LeadModel, LengthRate, coordinate_lead, tracking_errors
from wrist.control.force import STALE_MS, IncrPiState, WristForceV2Params, wrist_force_v2_step
from wrist.control.impedance import WristImpedanceParams, wrist_impedance_torque
from wrist.control.position import MODEL_AXIS_SIGN
from wrist.feedback.snapshot import POSE_MAX_S
from wrist.geometry.model import positive_null_direction, wrist_eval

C = (108649.77, 118527.03, -118527.03)
TRIM = tuple(-1 if c > 0 else 1 for c in C)
PERIOD = 0.01
ZERO = (0.0, 0.0)
J = (0.0093, 0.0025)
IMP = WristImpedanceParams(3.0, 5.0, deadband_deg=0.1, tau_r_max=2.0, tau_p_max=2.0)


@dataclass(frozen=True)
class Case:
    name: str
    axis: tuple = ZERO  # 外部指定实际角度的正弦幅值，度
    hz: float = 1.0
    free: bool = False  # 改由实际力矩积分腕部运动
    preload: float = 3.0
    stiffness: tuple = (2000.0,) * 3  # N/m
    gains: tuple = (25.0,) * 3
    # 四条独立链路的整拍延迟，0 代表本拍即时到达
    delays: tuple = (0, 0, 0, 0)  # 编码器、张力、ABS、下行
    enc_every: int = 1
    lost_source: str = ""
    abs_every: int = 1  # 每隔多少个控制周期获取新位置
    republish_abs: bool = False  # 相同的旧值每拍换新收帧时间
    hidden_abs_lag: tuple = (0, 0, 0)  # 上位机不可见的逐路滞后


CASES = (
    Case("static"),
    Case("pitch", (0.0, 1.0)),
    Case("roll", (1.0, 0.0)),
    Case("dual", (1.0, 1.0)),
    Case("reversal", (0.0, 0.8), hz=3.0, preload=10.0),
    Case("saturation", (2.5, 2.5), hz=2.0, preload=20.0),
    Case("impedance", free=True),
    Case("external_push", free=True),
    Case("preload_step"),
    Case("unequal", (0.5, 0.5), stiffness=(1500.0, 2500.0, 2200.0), gains=(25.0, 18.0, 25.0)),
    Case("delay", (0.5, 0.5), delays=(1, 1, 1, 1)),
    Case("duplicate", (0.5, 0.5), enc_every=2),
    Case("lost_abs", (0.0, 0.5), lost_source="abs"),
    Case("lost_encoder", (0.0, 0.5), lost_source="encoder"),
    Case("lost_tension", (0.0, 0.5), lost_source="tension"),
)

# 四条链路的影响分开看。只改指定的因素，控制器一律使用同一套响应参数。
TIMING_CASES = (
    Case("fresh", (0.5, 0.5)),
    Case("abs_every_20ms", (0.5, 0.5), abs_every=2),
    Case("abs_every_70ms", (0.5, 0.5), abs_every=7),
    Case("cached_abs_70ms", (0.5, 0.5), abs_every=7, republish_abs=True),
    Case("m28_20ms_late", (0.5, 0.5), hidden_abs_lag=(0, 2, 0)),
    Case("abs_20ms_late", (0.5, 0.5), delays=(0, 0, 2, 0)),
    Case("cmd_20ms_late", (0.5, 0.5), delays=(0, 0, 0, 2)),
    Case("plant_gain_9.8", (0.5, 0.5), gains=(9.8,) * 3),
    Case("plant_gain_35", (0.5, 0.5), gains=(35.0,) * 3),
)


def geometry(q):
    """q 为界面系弧度。只在模型边界转换轴向。"""
    angles = tuple(s * x for s, x in zip(MODEL_AXIS_SIGN, q))
    m = wrist_eval(*angles)
    n = positive_null_direction(*angles, out_model=m)
    if n is None or not m.math_valid or min(n) < 0.05:
        raise ValueError("invalid_pose")
    lengths = tuple(a + b for a, b in zip(*m.s_m))
    r_ui = tuple(tuple(s * x for x in row) for s, row in zip(MODEL_AXIS_SIGN, m.r_m))
    return lengths, r_ui, n


def simulate(case, variant, *, model=LeadModel(25.0, 3250.0), beta=0.5, ticks=160):
    """对每种算法独立推进执行器与弹性模型。停环时终止，绝不自动重新启动。"""
    if variant not in "ABCD" or len(variant) != 1:
        raise ValueError(variant)
    q, omega = list(ZERO), list(ZERO)
    l0, _, n0 = geometry(q)
    init = [case.preload * x for x in n0]
    pos = [0.0] * 3
    state, rate = IncrPiState(), LengthRate()
    qhist, fhist, phist, cmds = [], [], [], []
    delay_q, delay_f, delay_p, delay_cmd = case.delays
    ref = l0
    f_sq = tau_sq = t_sq = angle_sq = 0.0
    peak, minimum, low_ms, speed_ms, reduced, slack_ms = 0.0, math.inf, 0, 0, 0, 0
    stop, count = "ok", 0

    def observe():
        lengths, r, null = geometry(q)
        # counts/c 表示放绳量。C3 负号来自标定，不能用绝对值。
        f = tuple(
            max(0.0, init[i] + case.stiffness[i] * (lengths[i] - l0[i] - pos[i] / C[i]))
            for i in range(3)
        )
        return f, r, null

    for k in range(ticks):
        t = k * PERIOD
        if not case.free:
            q = [math.radians(a) * math.sin(2 * math.pi * case.hz * t) for a in case.axis]
        real_f, real_r, real_n = observe()
        qhist.append(tuple(q))
        fhist.append(real_f)
        phist.append(tuple(round(x) for x in pos))
        qi = max(0, k - delay_q)
        qi -= qi % case.enc_every
        fi = max(0, k - delay_f)
        ai = max(0, k - delay_p)
        ai -= ai % case.abs_every
        if case.lost_source == "abs":
            ai = min(ai, 30)
        abs_rx = k if case.republish_abs and case.lost_source != "abs" else ai
        if case.lost_source == "encoder":
            qi = min(qi, 30)
        if case.lost_source == "tension":
            fi = min(fi, 30)
        if (k - qi) * PERIOD > POSE_MAX_S:
            stop = "stale_encoder"
            break
        if (k - fi) * PERIOD * 1000 > STALE_MS:
            stop = "stale_tension"
            break
        if (k - abs_rx) * PERIOD > POSE_MAX_S:
            stop = "stale_abs"
            break
        feedback = fhist[fi]
        lengths, r, n = geometry(qhist[qi])
        if variant in "CD" and min(feedback) <= 0:
            stop = "zero_tension"
            break
        floor = case.preload
        if case.name == "preload_step" and t >= 0.3:
            floor = 6.0
        target = (0.6, 0.6) if case.name == "impedance" and 0.2 <= t < 0.9 else ZERO
        req = wrist_impedance_torque(IMP, *map(math.degrees, qhist[qi]), *target)[:2]
        if not case.free:
            req = ZERO
        target_f = []

        def allocate(matrix, null, tr, tp, preload, fmin, fmax):
            f, flags, alpha, _ = allocation_step(matrix, null, tr, tp, preload, fmin, fmax - 1.0)
            if f is not None:
                target_f.extend(f)
            return f, flags, alpha

        params = WristForceV2Params(
            req,
            floor,
            0.0,
            0.0,
            TRIM,
            8000.0,
            50.0,
            0.3,
            0.0,
            r,
            n,
            500.0,
            20.0,
            18.0,
            30.0,
            reverse_reset_n=0.15,
            ff_length=lengths,
            ff_length_ref=ref,
            k_ff=C,
            ff_gain=beta if variant == "B" else 0.0,
        )
        step, _, _ = wrist_force_v2_step(params, state, feedback, (k - fi) * 10.0, PERIOD, allocate)
        if step is None:
            stop = "rejected"
            break
        ref = lengths
        base = [phist[max(0, ai - lag)][i] for i, lag in enumerate(case.hidden_abs_lag)]
        if variant in "CD":
            sample = rate.sample(
                (qi * PERIOD,) * 2,
                t,
                lengths,
                C,
                model.filter_s,
                feedback_at=(abs_rx * PERIOD, fi * PERIOD),
            )
            lead = coordinate_lead(
                model,
                PERIOD,
                sample.velocity,
                beta,
                step,
                (500,) * 3,
                [-8000 - x for x in base],
                [8000 - x for x in base],
                coordinated=variant == "D",
                tension_bounds=(feedback, 0.3, 49.0, TRIM),
            )
            for i in range(3):
                state.apply_travel_limit(i, step[i] - lead.pi[i], TRIM[i])
            step = lead.step
            reduced += lead.gamma < 1.0
        cmds.append([max(-8000, min(8000, x + int(d))) for x, d in zip(base, step)])
        cmd = cmds[k - delay_cmd] if k >= delay_cmd else (0, 0, 0)
        # 对照真实张力和当前拍分配目标。相同姿态下分解执行误差。
        et, er, ep = tracking_errors(real_r, real_n, real_f, target_f)
        f_sq += sum((a - b) ** 2 for a, b in zip(real_f, target_f)) / 3
        t_sq += et * et
        tau_sq += er * er + ep * ep
        angle_sq += sum((math.degrees(a) - b) ** 2 for a, b in zip(q, target))
        count += 1
        for sub in range(10):
            if not case.free:
                q = [
                    math.radians(a) * math.sin(2 * math.pi * case.hz * (t + sub * 0.001))
                    for a in case.axis
                ]
            f, jac, _ = observe()
            peak, minimum = max(peak, *f), min(minimum, *f)
            low_ms += min(f) < 0.3 - 1e-9
            slack_ms += min(f) <= 0
            if case.free:
                for i in range(2):
                    ext = (
                        0.03 if case.name == "external_push" and i == 1 and 0.3 <= t < 0.5 else 0.0
                    )
                    tau = sum(a * b for a, b in zip(jac[i], f)) + ext
                    omega[i] += (tau - 0.04 * omega[i]) / J[i] * 0.001
                    q[i] += omega[i] * 0.001
            saturated = False
            for i in range(3):
                v = case.gains[i] * (cmd[i] - pos[i])
                saturated |= abs(v) > 3250
                pos[i] += max(-3250, min(3250, v)) * 0.001
            speed_ms += saturated

    def rms(x):
        return round(math.sqrt(x / count), 6) if count else math.nan

    return dict(
        case=case.name,
        variant=variant,
        beta=0.0 if variant == "A" else beta,
        ticks=count,
        stop=stop,
        f_rms_N=rms(f_sq),
        torque_rms_Nm=rms(tau_sq),
        common_rms_N=rms(t_sq),
        min_N=round(minimum, 4),
        peak_N=round(peak, 4),
        low_ms=low_ms,
        slack_ms=slack_ms,
        saturated_ms=speed_ms,
        scaled_ticks=reduced,
        angle_rms_deg=rms(angle_sq) if case.free else None,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", help="可选，写入新的 CSV 文件")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--sweep", action="store_true", help="另比较 D 组多个前馈系数")
    group.add_argument(
        "--timing", action="store_true", help="单独比较 ABS 更新、链路延迟与增益失配"
    )
    args = parser.parse_args()
    cases = TIMING_CASES if args.timing else CASES
    rows = [simulate(case, v) for case in cases for v in "ABCD"]
    print("离线假设，仅完整且未停环的同工况可比较。张力 RMS (N)，* 表示出现零张力。")
    for case in cases:
        scores = [
            str(r["f_rms_N"]) + ("*" if r["slack_ms"] else "") if r["stop"] == "ok" else r["stop"]
            for r in rows
            if r["case"] == case.name
        ]
        print(f"{case.name:16} " + "  ".join(f"{v}={s}" for v, s in zip("ABCD", scores)))
    if args.sweep:
        for beta in (0.25, 0.75, 1.0):
            group = [simulate(case, "D", beta=beta) for case in CASES if not case.lost_source]
            rows.extend(group)
            print(
                "D β=",
                beta,
                "低于 0.3 N 或中止",
                [r["case"] for r in group if r["low_ms"] or r["stop"] != "ok"],
            )
    if args.csv:
        with open(args.csv, "x", encoding="utf-8-sig", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()

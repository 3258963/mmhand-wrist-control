"""三绳腕部的离线辨识和增益筛选。仅从 CSV/JSON 读取，不连接设备、不写回参数。

从仓库根目录运行 python -m tools.wrist_offline_review
"""

import argparse
import math
from pathlib import Path

import numpy as np

from tools.review_inputs import Capture, load_inputs, read
from wrist.control.allocation import allocation_step
from wrist.control.force import IncrPiState, wrist_tension_cable_step
from wrist.control.impedance import RateFilter, WristImpedanceParams, wrist_impedance_torque
from wrist.control.position import MODEL_AXIS_SIGN, SERVO_LEAD_GAIN_S
from wrist.feedback.snapshot import POSE_MAX_S
from wrist.geometry.model import positive_null_direction, wrist_eval


def extract_steps(t, pos, command, speed):
    starts = np.flatnonzero(np.abs(np.diff(command)) >= 100) + 1
    changes = np.flatnonzero(np.diff(command)) + 1
    for i in starts:
        if (
            abs(pos[i] - command[i - 1]) > 12
            or abs(speed[i]) > 100
            or not np.isfinite([pos[i], speed[i]]).all()
        ):
            continue
        end = min(
            np.searchsorted(t, t[i] + 0.85),
            changes[np.searchsorted(changes, i) + 1] if changes[-1] > i else len(t),
        )
        if end - i < 9 or t[end - 1] - t[i] < 0.15:
            continue
        amp = command[i] - pos[i]
        y = (pos[i:end] - pos[i]) * np.sign(amp)
        if not np.isfinite(y).all() or y.max() < min(30, abs(amp) / 3):
            continue
        yield t[i:end] - t[i], y, abs(amp), np.abs(speed[i:end])


def predict(t, amplitude, speed, gain, delay):
    """积分 dy/dt = min(v_max, gain * (target-y)) 的阶跃闭式解。"""
    dt = np.maximum(0, t - delay)
    cruise = np.maximum(0, amplitude / speed - 1 / gain)
    return np.minimum(dt, cruise) * speed + np.minimum(amplitude, speed / gain) * (
        1 - np.exp(-gain * np.maximum(0, dt - cruise))
    )


def fit_servo(steps):
    if len(steps) < 4:
        return None
    train = [s for i, s in enumerate(steps) if i % 4]
    test = steps[::4]
    vmax = np.nanpercentile(np.concatenate([s[3] for s in train]), 99.5)
    if not math.isfinite(vmax) or vmax <= 0:
        return None

    def pack(samples):
        return np.concatenate(
            [np.stack([t, y, np.full_like(t, a)]) for t, y, a, _ in samples], axis=1
        )

    t, y, a = pack(train)

    # 距目标很远时主要在测速度饱和，不能由这一段推断小误差斜率。
    def score(g, lag):
        err = predict(t, a, vmax, g, lag) - y
        return float(np.mean(np.minimum(err**2, 150**2)))

    _, gain, delay = min(
        (score(g, lag), g, lag) for g in range(3, 81) for lag in np.arange(0, 0.181, 0.005)
    )
    t, y, a = pack(test)
    err = predict(t, a, vmax, gain, delay) - y
    tail = [abs(a - y[-1]) for t, y, a, v in steps if t[-1] > a / vmax + 0.3 and v[-1] == 0]
    residual = float(np.percentile(tail, 90)) if len(tail) >= 3 else None
    return dict(
        n=len(steps),
        held_out=len(test),
        vmax=vmax,
        gain=gain,
        delay=delay,
        rms=np.mean(err**2) ** 0.5,
        residual=residual,
        tail_n=len(tail),
    )


def estimate_lag(t, raw, tf, filtered):
    delays = np.arange(0, 0.151, 0.005)

    def rms(delay):
        residual = filtered - np.interp(tf - delay, t, raw)
        return np.mean((residual - np.median(residual)) ** 2) ** 0.5

    return min(delays, key=rms)


def rope_fit(x, f, direction):
    """分段拟合 F = k * 伸长 + 截距 + 收放方向偏差。低激励时不报告回差。"""
    valid = np.isfinite(x + f + direction) & (f > 0.5)
    x, f, direction = x[valid], f[valid], direction[valid]
    if len(x) < 20 or np.ptp(f) < 1 or np.ptp(x) < 0.02:
        return None
    # 方向偏差需要两侧都有激励，拟合值不能等同于机械死区。
    use_dir = min((direction > 0).sum(), (direction < 0).sum()) >= 8
    columns = [x - np.mean(x), np.ones(len(x))]
    if use_dir:
        columns.append(direction)
    design = np.array(columns).T
    if np.linalg.matrix_rank(design) != len(columns):
        return None
    coef = np.linalg.lstsq(design, f, rcond=None)[0]
    residual = f - design @ coef
    r2 = 1 - np.sum(residual**2) / np.sum((f - f.mean()) ** 2)
    gap = abs(2 * coef[2] / coef[0]) if use_dir and coef[0] > 0 else None
    return dict(n=len(f), slope=coef[0], gap=gap, rms=np.mean(residual**2) ** 0.5, r2=r2)


def inspect_capture(group: Capture, calib):
    """对齐同一次记录的诊断、编码器和电机表，再计算延迟与表观刚度。"""
    d = read(group.diag, ["t_s", "roll_deg", "pitch_deg", "f1_N", "f2_N", "f3_N"], valid_only=True)
    e = read(group.encoder, ["t_s", "J16", "J17"], min_samples=5)
    s = read(group.servo, ["t_s", "M27_abs", "M28_abs", "M29_abs"], position_only=True)
    if not all(np.isfinite(table).all() for table in (d, e, s)):
        raise ValueError(f"{group.diag.name} 组包含空值或非有限值，请核对采集列")
    # 只分析三张表共用的时间段，避免对没有采样的区间做常值外推。
    lo = max(d[0, 0], e[0, 0], s[0, 0])
    hi = min(d[-1, 0], e[-1, 0], s[-1, 0])
    d = d[(d[:, 0] >= lo) & (d[:, 0] <= hi)]
    if len(d) < 2:
        raise ValueError(f"{group.diag.name} 组三张表没有足够的公共时间段")
    if not ((e[:, 1:] >= 0) & (e[:, 1:] < 16384)).all():
        raise ValueError("角度样本含断线值")
    raw = np.unwrap(e[:, 1:] * (2 * np.pi / 16384), axis=0) * [1, -1] * (180 / np.pi)
    lag = [estimate_lag(e[:, 0], raw[:, j], d[:, 0], d[:, 1 + j]) for j in (0, 1)]
    rate = RateFilter(tau_s=0.03, dt_max=POSE_MAX_S)
    omega = np.asarray([rate.update(*q, t) for q, t in zip(raw, e[:, 0])])
    interval = np.diff(e[:, 0])
    usable = (interval >= 0.002) & (interval <= POSE_MAX_S)
    # 用两轴过去 5 帧各自极差都小于 0.1° 的静止片段估计噪声。
    quiet = (
        np.ptp(np.lib.stride_tricks.sliding_window_view(raw, 5, axis=0), axis=2).max(axis=1) < 0.1
    )
    quiet &= usable[3:]
    noise = np.std(omega[4:][quiet], axis=0) if quiet.sum() > 20 else None
    synced_angles = np.array([np.interp(d[:, 0] + lag[j], d[:, 0], d[:, j + 1]) for j in (0, 1)]).T
    q = np.radians(synced_angles * MODEL_AXIS_SIGN + calib.zero_offset_deg)
    length = np.array([wrist_eval(*pair).s_m[0] for pair in q])
    fits = []
    for i, k in enumerate(calib.k_counts_per_m):
        pos = np.interp(d[:, 0], s[:, 0], s[:, i + 1]) / k
        x = 1000 * (length[:, i] - pos)
        direction = np.sign(-np.gradient(pos))
        fits.append(rope_fit(x, d[:, 3 + i], direction))
    return lag, fits, np.max(d[:, 3]), usable.mean(), noise, (interval <= 0.05).mean()


def pi_case(kp, ki, gain, delay, slope, *, legacy=False, vmax=3200):
    """固定姿态单缆 3→12→3 N，增量式位置目标。slope 为 N/count。"""
    state = IncrPiState()
    force, integ, resid = 3.0, 0.0, 0.0
    side = 0
    lag = [0.0] * max(0, round(delay * 100))
    trace = []
    max_delta = vmax * 0.01
    for j in range(400):
        target = 12.0 if j < 200 else 3.0
        e = target - force
        if legacy:
            err = e if abs(e) > 0.05 else 0.0
            if abs(err) >= 0.15:
                if side * err < 0:
                    integ = 0.0
                side = np.sign(err)
            resid += np.clip(kp * err + integ, -500, 500)
            lead = round(resid)
            resid -= lead
            integ = np.clip(integ + ki * err * 0.01, -30, 30)
        else:
            lead = wrist_tension_cable_step(
                state,
                0,
                e,
                kp=kp,
                ki=ki,
                dt=0.01,
                max_step=500,
                i_term_lim=30,
                reverse_reset_n=0.15,
            )
        lag.append(lead)
        force = max(0.0, force + slope * max(-max_delta, min(max_delta, gain * lag.pop(0) * 0.01)))
        trace.append(force)
    steps = np.asarray(trace).reshape(2, -1)
    err = steps - np.array([[12.0], [3.0]])
    return (
        max(err[0].max(), -err[1].min(), 0.0),
        np.abs(err).mean(),
        np.std(err[:, -50:], axis=1).max(),
    )


def damping_cases(k, d, angle_delay):
    """线性化单轴敏感性分析。惯量和机械阻尼为假设，不能用于推断实测性能。"""
    dt = 0.01
    hold = round(angle_delay / dt)
    q = np.zeros(3)
    omega = np.zeros(3)
    speed = np.zeros(3)
    torque = np.zeros(3)
    history, trace = [q.copy()] * hold, []
    inertia = np.array([0.003, 0.01, 0.03])
    for _ in range(300):
        history.append(q.copy())
        speed += 0.25 * (omega - speed)
        demand = k * (math.radians(5.0) - history.pop(0)) - d * speed
        torque += 0.2 * (demand - torque)
        omega += dt * (torque - 0.05 * omega) / inertia
        q += dt * omega
        if abs(q).max() > math.radians(25.0):
            return (math.inf,) * 3
        trace.append(np.degrees(q))
    error = np.asarray(trace) - 5.0
    return max(0.0, error.max()) * 20, np.abs(error).mean(), np.abs(error[-50:]).max()


def replay(roll_enabled):
    """固定换向算例，只回算指令，不外推实测峰值。"""
    r, p = 2.83, 12.64
    params = WristImpedanceParams(3.0, 3.0)
    tr, tp, _ = wrist_impedance_torque(params, r, p, -9.97, -12.56)
    rr, pp = np.radians(np.array([r, p]) * MODEL_AXIS_SIGN)
    model = wrist_eval(rr, pp)
    null = positive_null_direction(rr, pp, out_model=model)
    tau = np.array([tr if roll_enabled else 0.0, tp]) * MODEL_AXIS_SIGN
    f, _, alpha, _ = allocation_step(model.r_m, null, *tau, 3.0, 0.3, 49.0)
    return f, alpha


def audit_geometry():
    """按 1° 网格核对 V4 导数与 UI 坐标分配恒等式，差分步长用弧度。"""
    poses = allocations = failures = 0
    max_derivative_error = max_torque_error = 0.0
    h = 1e-6
    for r in range(-25, 26):
        for p in range(-25, 46):
            q = (math.radians(r), math.radians(p))
            out = wrist_eval(*q)
            null = positive_null_direction(*q, out_model=out)
            poses += 1
            if not out.angle_in_range or not out.math_valid or null is None:
                failures += 1
                continue
            for j in range(2):

                def lengths(delta):
                    pos = list(q)
                    pos[j] += delta
                    return [a + b for a, b in zip(*wrist_eval(*pos).s_m)]

                for x, y, arm in zip(lengths(h), lengths(-h), out.r_m[j]):
                    err = abs((x - y) / (2 * h) + arm)
                    max_derivative_error = max(max_derivative_error, err)
                    failures += int(not math.isfinite(err) or err > 1e-8)
            for i in range(8):
                request = (math.cos(i * math.pi / 4), math.sin(i * math.pi / 4))
                torque = [t * s for t, s in zip(request, MODEL_AXIS_SIGN)]
                forces, _, alpha, _ = allocation_step(out.r_m, null, *torque, 3.0, 0.3, 49.0)
                allocations += 1
                if (
                    forces is None
                    or not 0 <= alpha <= 1
                    or not all(0.3 - 1e-8 <= f <= 49 + 1e-8 for f in forces)
                ):
                    failures += 1
                    continue
                for row, sign, desired in zip(out.r_m, MODEL_AXIS_SIGN, request):
                    realized = sign * sum(a * f for a, f in zip(row, forces))
                    err = abs(realized - alpha * desired)
                    max_torque_error = max(max_torque_error, err)
                    failures += int(not math.isfinite(err) or err > 1e-8)
    return dict(
        poses=poses,
        allocations=allocations,
        failures=failures,
        max_derivative_error=max_derivative_error,
        max_torque_error=max_torque_error,
    )


def report(location: Path | None = None):
    inputs = load_inputs(location) if location is not None else None
    audit = audit_geometry()
    print("V4 网格自检", audit)
    if audit["failures"]:
        raise RuntimeError("几何或分配检查未通过")
    if inputs is None:
        return
    fits = fit_direct_runs(inputs.direct) if inputs.direct else []
    if inputs.captures:
        inspect_groups(inputs.captures, inputs.calibration, fits)


def fit_direct_runs(paths):
    columns = ["t_s"] + [f"M{m}_{field}" for m in (27, 28, 29) for field in ("abs", "tgt", "speed")]
    runs = [read(path, columns) for path in paths]
    print("直控阶跃拟合，每四个合格阶跃留出一个，位置误差单位 counts")
    fits = []
    for j, motor in enumerate((27, 28, 29)):
        samples = [
            step
            for data in runs
            for step in extract_steps(data[:, 0], *data[:, 1 + 3 * j : 4 + 3 * j].T)
        ]
        fit = fit_servo(samples)
        fits.append(fit)
        print(
            motor,
            {k: round(float(v), 4) if v is not None else None for k, v in fit.items()}
            if fit
            else "样本不足",
        )
    return fits


def inspect_groups(groups, calib, fits):
    delays = []
    for group in groups:
        lag, ropes, peak, usable, noise, old = inspect_capture(group, calib)
        delays.extend(lag)
        print(
            group.diag.name,
            "角度延迟 ms",
            np.round(np.array(lag) * 1000),
            "≤50ms",
            round(old, 3),
            "有效速度间隔比例",
            round(usable, 3),
            "静止段角速度标准差 °/s",
            noise,
            "C1 峰值 N",
            peak,
        )
        for j, fit in enumerate(ropes):
            print(
                "C" + str(j + 1),
                {k: round(float(v), 4) if v is not None else None for k, v in fit.items()}
                if fit
                else "激励不足",
            )
    if any(fits):
        print("PI 筛选，指标依次为最坏过冲 N、平均绝对误差 N、末段最大标准差 N")
    for j, (spool, fit) in enumerate(zip(calib.k_counts_per_m, fits)):
        if fit is None:
            continue
        gains = [SERVO_LEAD_GAIN_S, fit["gain"]]
        scenarios = [
            (g, lag, 1000 * stiffness / abs(spool))
            for g in gains
            for lag in (0.02, fit["delay"])
            for stiffness in (2.75, 5.5, 8.25)
        ]

        def metrics(p, i, legacy=False):
            results = np.asarray(
                [pi_case(p, i, *case, legacy=legacy, vmax=fit["vmax"]) for case in scenarios]
            )
            return results[:, 0].max(), results[:, 1].mean(), results[:, 2].max()

        p0 = [15, 20, 20][j]
        choices = [
            (p, i, metrics(p, i))
            for p in (1, 2, 3, 4, 6, 9, 12, 15, 18, 20)
            for i in (0, 1, 3, 6, 12, 18)
        ]
        best = min(choices, key=lambda x: x[2][0] + 4 * x[2][1] + 2 * x[2][2])
        print(
            "C" + str(j + 1),
            "原增益",
            (p0, 18),
            np.round(metrics(p0, 18, True), 4),
            "新算法同增益",
            np.round(metrics(p0, 18), 4),
            "候选",
            best[:2],
            np.round(best[2], 4),
        )
    print("单轴 5°，指标依次为最坏过冲 %、平均绝对误差 °、末段最大误差 °")
    print("另列 K=4 的两组 D 敏感性结果，不改变软件自动调参范围")
    for d in (0.0, 1.0):
        print("K 4 D", d, np.round(damping_cases(4.0, d, max(delays)), 3))
    for k in (3.0, 2.5, 2.0, 1.5, 1.0):
        options = [(d, damping_cases(k, d, max(delays))) for d in np.arange(0.0, 0.351, 0.025)]
        best = min(options, key=lambda x: x[1][0] / 10 + x[1][1] + 2 * x[1][2])
        print(
            "K",
            k,
            "D=0",
            np.round(options[0][1], 3),
            "候选 D",
            round(float(best[0]), 3),
            np.round(best[1], 3),
        )
    for enabled in (True, False):
        f, alpha = replay(enabled)
        print("换向 ROLL", enabled, "三缆目标 N", np.round(f, 3), "α", round(alpha, 4))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--data", type=Path, help="可选。指定本地清单 JSON 文件或含 review.json 的目录"
    )
    try:
        report(parser.parse_args(argv).data)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()

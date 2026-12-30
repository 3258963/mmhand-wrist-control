"""阻抗外环整定。用分轴角度阶跃评估刚度与阻尼，保留力矩饱和信息。"""

from __future__ import annotations

import math

ROLL = 0
PITCH = 1

# 每档时长 [s]
SETTLE_S = 2.0
STEP_HOLD_S = 6.0
# 阶跃幅度 [deg]
STEP_DEG = 5.0
# 档定义：(名字, kind, axis, 目标角 deg)
KIND_BASE = "base"
KIND_STEP = "step"

# 增益上下界
BOUNDS = {
    "k": (0.2, 3.0),
    "d": (0.0, 0.35),
    "tau_max": (0.05, 1.5),
    "tau_ff": (-0.6, 0.6),
}


def stages(step_deg: float = STEP_DEG):
    """返回 [(name, kind, axis, target_deg)]；axis None = 回基准。"""
    return [
        ("回基准", KIND_BASE, None, 0.0),
        ("roll +", KIND_STEP, ROLL, +step_deg),
        ("roll 回中", KIND_STEP, ROLL, 0.0),
        ("roll −", KIND_STEP, ROLL, -step_deg),
        ("pitch +", KIND_STEP, PITCH, +step_deg),
    ]


def total_seconds(step_deg: float = STEP_DEG) -> float:
    return SETTLE_S + STEP_HOLD_S * (len(stages(step_deg)) - 1)


def stage_count() -> int:
    return len(stages())


def command_at(t_s: float, step_deg: float = STEP_DEG):
    """按时间给出当前档：`(idx, name, kind, axis, target_deg, local_s)`。"""
    t = max(0.0, float(t_s))
    idx = 0
    for i, (_n, _k, _a, _tgt) in enumerate(stages(step_deg)):
        dur = SETTLE_S if i == 0 else STEP_HOLD_S
        if t < dur or i == len(stages(step_deg)) - 1:
            idx = i
            break
        t -= dur
    name, kind, axis, tgt = stages(step_deg)[idx]
    return idx, name, kind, axis, tgt, t


def summary_text(step_deg: float = STEP_DEG) -> str:
    return (
        f"阻抗自动调参 {stage_count()} 档 / 共 {total_seconds(step_deg):g}s："
        f"回基准={SETTLE_S:g}s、"
        f"roll±{step_deg:g}°/回中/pitch+{step_deg:g}° 各 {STEP_HOLD_S:g}s"
    )


# ---------------------------------------------------------------- 数据分析


def read_csv(path):
    """读 `run_data/imp/*.csv` → (meta, data)。缺列返回 (None, None)。"""
    hdr, rows = [], []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("#"):
                hdr.append(line[1:].strip())
            elif line.strip():
                rows.append(line.rstrip("\n"))
    if len(rows) < 20:
        return None, None
    head = rows[0].split(",")
    data = {h: [] for h in head}
    for r in rows[1:]:
        parts = r.split(",")
        if len(parts) < len(head):
            continue
        for i, h in enumerate(head):
            if h == "stage":
                data[h].append(parts[i])
            else:
                try:
                    data[h].append(float(parts[i]))
                except ValueError:
                    data[h].append(float("nan"))
    return {"header": " ".join(hdr)}, data


def _per_stage(data):
    """把行按 stage 分档（stage 列存的是档序号字符串）。"""
    st = data.get("stage") or []
    out = {}
    for i, v in enumerate(st):
        try:
            s = int(float(v))
        except (TypeError, ValueError):
            continue
        out.setdefault(s, []).append(i)
    return out


def metrics(data, k_roll: float, k_pitch: float):
    """按档算指标：`[{stage, name, axis, cables:[...]}]`（这里只有一"轴"两路）。"""
    groups = _per_stage(data)
    t_all = data.get("t_s") or []
    res = []
    stg = stages()
    for s, idx in sorted(groups.items()):
        if s < 0 or s >= len(stg):
            continue
        name, kind, axis, tgt = stg[s]
        rec = {"stage": s, "name": name, "kind": kind, "axis": axis, "target_deg": tgt, "axes": []}
        for ax, key_ang, key_tau, key_alpha, k in (
            (ROLL, "roll_deg", "tau_roll", "alpha", k_roll),
            (PITCH, "pitch_deg", "tau_pitch", "alpha", k_pitch),
        ):
            ang = [data[key_ang][i] for i in idx if key_ang in data]
            tau = [data[key_tau][i] for i in idx if key_tau in data]
            alp = [data[key_alpha][i] for i in idx if key_alpha in data]
            if len(ang) < 20:
                continue
            t0 = t_all[idx[0]] if t_all else 0.0
            t = [(t_all[i] - t0) for i in idx] if t_all else list(range(len(ang)))
            a0 = ang[0]
            span = (tgt - a0) if kind == KIND_STEP and axis == ax else 0.0
            entry = {"axis": ax}
            if alp:
                caps = data.get("alpha_cap")
                entry["alpha_min"] = min(alp)
                if caps:
                    entry["physical_alpha_min"] = min(
                        a / max(caps[j], 1e-6) for a, j in zip(alp, idx)
                    )
            if span != 0.0 and abs(span) > 0.2:
                d = 1.0 if span > 0 else -1.0
                peak = max(d * v for v in ang) * d
                entry["os_pct"] = max(0.0, d * (peak - tgt) / abs(span) * 100.0)
                # 进入 ±5% 跨度的时间
                tol = 0.05 * abs(span)
                settle = None
                for j, v in enumerate(ang):
                    if abs(v - tgt) > tol:
                        settle = t[j]
                entry["settle_s"] = settle if settle is not None else 0.0
            # 力矩是否兑现：稳态实测 τ 与 K×e 之比
            if tau and kind == KIND_STEP and axis == ax:
                tail = tau[int(len(tau) * 0.6) :]
                tau_ss = sum(tail) / max(1, len(tail))
                e_ss = tgt - ang[-1]
                need = k * math.radians(e_ss)
                entry["tau_ss"] = tau_ss
                entry["need_tau"] = need
                entry["tau_ratio"] = (abs(tau_ss) / abs(need)) if abs(need) > 1e-6 else 1.0
            rec["axes"].append(entry)
        res.append(rec)
    return res


# ---------------------------------------------------------------- 调参规则


def _clamp(v, key):
    lo, hi = BOUNDS[key]
    return max(lo, min(hi, v))


def tune(stage_metrics, gains, max_rounds_hit=False, *, enabled=(True, True)):
    """本轮指标 → 下一轮阻抗增益。

    Args:
        stage_metrics: `metrics()` 的输出
        gains: `{"k": [k_roll, k_pitch], "d": [..], "tau_ff": [..]}`
        max_rounds_hit: 轮数用完 → 只保守（不再涨 K）
        enabled: 本轮实际参与的轴，未选轴不参与收敛判定

    Returns:
        `(new_gains, notes, converged)`
    """
    k = list(gains["k"])
    d = list(gains["d"])
    ff = list(gains.get("tau_ff", [0.0, 0.0]))
    notes, converged = [], True

    for ax in (ROLL, PITCH):
        alpha_min = 1.0
        os_worst = 0.0
        settle_worst = 0.0
        if not enabled[ax]:
            notes.append("未参与调参，保留原增益")
            continue
        for rec in stage_metrics:
            if rec.get("axis") != ax:
                continue  # 其他轴阶跃造成的分配饱和不能归因于本轴
            for e in rec["axes"]:
                if e["axis"] != ax:
                    continue
                alpha_min = min(alpha_min, e.get("physical_alpha_min", e.get("alpha_min", 1.0)))
                if "os_pct" in e:
                    os_worst = max(os_worst, e["os_pct"])
                if "settle_s" in e:
                    settle_worst = max(settle_worst, e["settle_s"])

        k0, d0, ff0 = k[ax], d[ax], ff[ax]
        axis_name = "roll" if ax == ROLL else "pitch"

        # ① 饱和：K 超了该位姿能力 → 必须降（比什么都优先）
        if alpha_min < 0.95:
            k[ax] *= 0.75
        # ② 过冲：调 D（D = 0.14·K 起，上限 0.35）
        if os_worst > 25.0:
            d[ax] = _clamp(max(d[ax], 0.14 * k[ax]) * 1.40, "d")
        elif os_worst > 12.0:
            d[ax] = _clamp(max(d[ax], 0.10 * k[ax]) * 1.15, "d")
        # ③ 太慢：只在不饱和、不过冲、且不封顶时才提 K
        elif os_worst < 8.0 and settle_worst > 1.2 and alpha_min >= 0.95 and not max_rounds_hit:
            k[ax] *= 1.15
        # ④ 已很稳但 D 明显过头（过冲到负、或 settle 反而变长）→ 略退 D
        if os_worst < 2.0 and d[ax] > 0.20:
            d[ax] = _clamp(d[ax] * 0.85, "d")

        k[ax] = _clamp(k[ax], "k")
        d[ax] = _clamp(d[ax], "d")

        d_k = abs(k[ax] - k0) / max(1e-9, k0)
        d_d = abs(d[ax] - d0)
        d_ff = abs(ff[ax] - ff0)
        if d_k > 0.05 or d_d > 0.01 or d_ff > 0.005:
            converged = False
        notes.append(
            f"{axis_name}: αmin={alpha_min:.2f} 超调{os_worst:.0f}% "
            f"整定{settle_worst:.1f}s → K {k0:g}→{k[ax]:g}, "
            f"D {d0:g}→{d[ax]:g}" + (f", τff {ff0:g}→{ff[ax]:g}" if ff0 != ff[ax] else "")
        )
    return ({"k": k, "d": d, "tau_ff": ff}, notes, converged)


def fmt(values) -> str:
    out = []
    for v in values:
        out.append(str(int(v)) if v == int(v) else f"{v:.2f}".rstrip("0").rstrip("."))
    return ",".join(out)

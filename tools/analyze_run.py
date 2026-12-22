"""对最新一轮自动调参 CSV 做一次完整指标提取。

覆盖三件事：
  1. 阶跃：5→8 N 上升时间/超调，8→5 N 下降时间（判"反向慢"是否还在）
  2. 频响：逐档正弦的幅值比与相位滞后（判 C2/C3 带宽）
  3. 节拍：dt 分布与追补比例（判"同一张力样本用两次"）

用法：python tools/analyze_run.py <csv>
"""
from __future__ import annotations

import csv
import io
import math
import sys
from collections import Counter


def load(path):
    f = io.open(path, encoding="utf-8")
    lines = [ln for ln in f if not ln.startswith("#")]
    return list(csv.DictReader(lines))


def by_stage(rows):
    out = {}
    for r in rows:
        out.setdefault(int(r["stage"]), []).append(r)
    return out


def fnum(r, key):
    try:
        return float(r[key])
    except (KeyError, TypeError, ValueError):
        return math.nan


def step_metrics(stage_rows, tgt_n, cable=1, start_n=None):
    """首次进入 ±0.1 N 的时间 + 朝目标方向的超调。

    下降阶跃（tgt < 起点）要看过冲是"低于目标"多少，不能沿用上升的 max 逻辑。
    """
    key = f"f{cable}"
    t0 = fnum(stage_rows[0], "t_s")
    target = tgt_n
    settle = None
    worst = None
    for r in stage_rows:
        t = fnum(r, "t_s") - t0
        v = fnum(r, key)
        if not math.isfinite(v):
            continue
        if start_n is not None and v < start_n:
            if worst is None or v < worst:
                worst = v
        else:
            if worst is None or v > worst:
                worst = v
        if settle is None and abs(v - target) <= 0.1:
            settle = t
    if worst is None:
        return None, math.nan, math.nan
    # 朝着目标继续越过目标的部分；没越过就是 0
    if start_n is None:
        over = (worst - target) / target * 100.0
    elif target > start_n:
        over = max(0.0, (worst - target)) / target * 100.0
    else:
        over = max(0.0, (target - worst)) / target * 100.0
    return settle, worst, over


def sine_metrics(stage_rows, cable=1):
    """单频正弦：最小二乘拟合幅值比与相位滞后（先线性去趋势）。"""
    ts, vs, tg = [], [], []
    for r in stage_rows:
        t = fnum(r, "t_s")
        v = fnum(r, f"f{cable}")
        tgt = fnum(r, f"f{cable}_tgt")
        if math.isfinite(t) and math.isfinite(v) and math.isfinite(tgt):
            ts.append(t)
            vs.append(v)
            tg.append(tgt)
    n = len(ts)
    if n < 20:
        return None
    t0 = ts[0]
    tt = [t - t0 for t in ts]
    # 目标正弦：找基值/幅值/频率
    base = sum(tg) / n
    amp_t = (max(tg) - min(tg)) / 2.0
    if amp_t <= 0:
        return None
    # 由目标过零间隔估频
    zc = []
    for i in range(1, n):
        a, b = tg[i - 1] - base, tg[i] - base
        if a == 0 or (a < 0) != (b < 0):
            zc.append(tt[i])
    if len(zc) < 4:
        return None
    freq = (len(zc) - 1) / (2.0 * (zc[-1] - zc[0]))
    w = 2 * math.pi * freq
    # 对实测做 sin/cos 最小二乘（同时吸收常数偏置与线性漂移）
    S = [[0.0] * 4 for _ in range(4)]
    B = [0.0] * 4
    basis = []
    for t, v in zip(tt, vs):
        row = (math.sin(w * t), math.cos(w * t), 1.0, t)
        basis.append(row)
        for i in range(4):
            B[i] += row[i] * v
            for j in range(4):
                S[i][j] += row[i] * row[j]
    # 高斯消元
    for i in range(4):
        p = max(range(i, 4), key=lambda k: abs(S[k][i]))
        S[i], S[p] = S[p], S[i]
        B[i], B[p] = B[p], B[i]
        if abs(S[i][i]) < 1e-12:
            return None
        for k in range(i + 1, 4):
            f = S[k][i] / S[i][i]
            for j in range(i, 4):
                S[k][j] -= f * S[i][j]
            B[k] -= f * B[i]
    x = [0.0] * 4
    for i in reversed(range(4)):
        s = B[i] - sum(S[i][j] * x[j] for j in range(i + 1, 4))
        x[i] = s / S[i][i]
    a_sin, a_cos = x[0], x[1]
    amp_v = math.hypot(a_sin, a_cos)
    phase_v = math.atan2(a_cos, a_sin)
    # 目标相位：同样拟合
    S2 = [[0.0] * 2 for _ in range(2)]
    B2 = [0.0] * 2
    for t, v in zip(tt, [g - base for g in tg]):
        r1, r2 = math.sin(w * t), math.cos(w * t)
        S2[0][0] += r1 * r1
        S2[0][1] += r1 * r2
        S2[1][0] += r1 * r2
        S2[1][1] += r2 * r2
        B2[0] += r1 * v
        B2[1] += r2 * v
    det = S2[0][0] * S2[1][1] - S2[0][1] * S2[1][0]
    if abs(det) < 1e-12:
        return None
    ts_in = (B2[0] * S2[1][1] - B2[1] * S2[0][1]) / det
    tc_in = (B2[1] * S2[0][0] - B2[0] * S2[1][0]) / det
    amp_in = math.hypot(ts_in, tc_in)
    phase_in = math.atan2(tc_in, ts_in)
    ratio = amp_v / amp_in if amp_in > 0 else math.nan
    lag_deg = math.degrees((phase_in - phase_v + math.pi) % (2 * math.pi) - math.pi)
    if lag_deg < 0:
        lag_deg += 360.0
    return freq, ratio, lag_deg


def dt_metrics(rows):
    ts = [fnum(r, "t_s") for r in rows]
    ts = [t for t in ts if math.isfinite(t)]
    d = [b - a for a, b in zip(ts, ts[1:]) if b > a]
    if not d:
        return None
    d.sort()
    med = d[len(d) // 2]
    dups = sum(1 for a, b in zip(ts, ts[1:]) if b == a)
    return med * 1000.0, dups / max(1, len(ts)) * 100.0, len(d)


def main():
    path = sys.argv[1]
    rows = load(path)
    print(f"文件: {path}\n数据行: {len(rows)}\n")
    st = by_stage(rows)
    for s in sorted(st):
        r0 = st[s][0]
        print(f"  stage {s}: kind={r0['kind']:8s} {len(st[s]):5d} 行  "
              f"tgt={r0['f1_tgt']}")

    print("\n=== 1) 阶跃（C1）===")
    if 1 in st:
        settle, peak, over = step_metrics(st[1], 8.0, start_n=5.0)
        print(f"  5→8 N: 进入±0.1N {settle if settle is None else f'{settle:.2f}s'}  "
              f"极值 {peak:.2f} N  过冲 {over:+.1f}%")
    if 2 in st:
        settle, peak, over = step_metrics(st[2], 5.0, start_n=8.0)
        print(f"  8→5 N: 进入±0.1N {settle if settle is None else f'{settle:.2f}s'}  "
              f"极值 {peak:.2f} N  过冲 {over:+.1f}%")

    print("\n=== 2) 频响（C1/C2/C3 幅值比 / 滞后）===")
    print(f"  {'频率':>7} {'C1 比/滞后':>16} {'C2 比/滞后':>16} {'C3 比/滞后':>16}")
    for s in sorted(st):
        if st[s][0]["kind"] != "sine":
            continue
        out = []
        for cable in (1, 2, 3):
            m = sine_metrics(st[s], cable)
            out.append("—" if m is None else f"{m[1]:.3f}/{m[2]:+.0f}°")
        hz = 0.0
        m1 = sine_metrics(st[s], 1)
        if m1:
            hz = m1[0]
        print(f"  {hz:7.3f} {out[0]:>16} {out[1]:>16} {out[2]:>16}")

    print("\n=== 3) 节拍 ===")
    m = dt_metrics(rows)
    if m:
        print(f"  dt 中位 {m[0]:.1f} ms   时间戳重复 {m[1]:.1f}%   n={m[2]}")
        if m[0] > 12.0:
            print("  ⚠ 节拍 > 12 ms：控制线程跑不满 100 Hz")


if __name__ == "__main__":
    main()

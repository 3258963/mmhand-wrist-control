"""张力环输出分解：P 项 / I 项 / 合计，三组同基值对照。

· P only : ki=0     —— 12-09 21:27
· I only : kp=0     —— 12-10 19:02（ITL=20）
· P + I  : 两者都有  —— 12-09 21:26（ITL=40）

三组都是 0.25 Hz / 4 N / 基值 [5,4,4]，只取 C1（唯一在受力的缆）。
用仓库里 `_incr_step` 的同一套递推，从实测张力离线反算积分状态。
"""
import csv
import io
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# 中文字体（Windows 自带，避免方块）
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

sys.path.insert(0, ".")
from wrist_force_law import _incr_step

DT = 0.01
DEADBAND = 0.05
MAX_STEP = 500.0

CASES = [
    ("P only\nkp=20 ki=0 ITL=40", "run_data/sine/sine_20261209_212720.csv",
     20.0, 0.0, 40.0),
    ("I only\nkp=0 ki=20 ITL=20", "run_data/sine/sine_20261210_190215.csv",
     0.0, 20.0, 20.0),
    ("P + I\nkp=20 ki=20 ITL=40", "run_data/sine/sine_20261209_212658.csv",
     20.0, 20.0, 40.0),
]
CABLE = 1          # C1


def load(path):
    return list(csv.DictReader(
        [ln for ln in io.open(path, encoding="utf-8") if not ln.startswith("#")]))


def decompose(rows, kp, ki, itl):
    integ = resid = 0.0
    T, F, G, P, I, DU, STEP = [], [], [], [], [], [], []
    for r in rows:
        try:
            t = float(r["t_s"])
            f = float(r[f"f{CABLE}"])
            tgt = float(r[f"f{CABLE}_tgt"])
        except (KeyError, ValueError, TypeError):
            continue
        e = tgt - f
        if abs(e) <= DEADBAND:
            e = 0.0
        lim_state = itl / ki if ki > 0 else 0.0
        integ = max(-lim_state, min(lim_state, integ))
        i_term = max(-itl, min(itl, ki * integ))
        p_term = kp * e
        du = max(-MAX_STEP, min(MAX_STEP, p_term + i_term))
        integ, resid, step = _incr_step(e, integ, resid, kp, ki, DT,
                                        MAX_STEP, itl)
        T.append(t); F.append(f); G.append(tgt)
        P.append(p_term); I.append(i_term); DU.append(du); STEP.append(step)
    return dict(t=T, f=F, tgt=G, p=P, i=I, du=DU, step=STEP)


fig, axes = plt.subplots(3, 3, figsize=(16, 10), sharex="col")
stats = []
for col, (label, path, kp, ki, itl) in enumerate(CASES):
    rows = load(path)
    d = decompose(rows, kp, ki, itl)
    t = d["t"]
    # 稳态段（后半）统计
    h = len(t) // 2
    def rms(v, s=0):
        seg = v[s:]
        return math.sqrt(sum(x * x for x in seg) / len(seg))
    stats.append((label.split("\n")[0], rms(d["p"], h), rms(d["i"], h),
                  rms(d["du"], h),
                  max(d["f"]) - min(d["f"])))

    ax = axes[0][col]
    ax.plot(t, d["tgt"], "k--", lw=1.0, label="目标")
    ax.plot(t, d["f"], lw=1.2, color="C0", label="实测")
    ax.set_title(label, fontsize=10)
    ax.set_ylabel("C1 张力 [N]")
    ax.grid(alpha=.3)
    ax.legend(fontsize=8)

    ax = axes[1][col]
    ax.plot(t, d["p"], lw=1.2, color="C1", label="P 项")
    ax.plot(t, d["i"], lw=1.2, color="C2", label="I 项")
    ax.plot(t, d["du"], lw=0.9, color="k", alpha=.55, label="合计")
    ax.set_ylabel("输出 [counts/拍]")
    ax.grid(alpha=.3)
    ax.legend(fontsize=8)

    ax = axes[2][col]
    err = [a - b for a, b in zip(d["tgt"], d["f"])]
    ax.plot(t, err, lw=1.0, color="C4")
    ax.axhline(0, color="k", lw=.6)
    ax.set_ylabel("误差 目标−实测 [N]")
    ax.set_xlabel("t [s]")
    ax.grid(alpha=.3)

fig.suptitle("张力环输出分解（C1，0.25 Hz / 4 N / 基值 5,4,4）", fontsize=13)
fig.tight_layout()
_REPO = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__)))))
out = os.path.join(_REPO, "analysis", "张力环输出分解_20261210.png")
fig.savefig(out, dpi=130)
print("saved", out)
print(f"\n{'配置':>10}{'|P| RMS':>12}{'|I| RMS':>12}{'|du| RMS':>12}{'摆幅N':>9}")
for name, pr, ir, dr, sw in stats:
    print(f"{name:>10}{pr:>12.2f}{ir:>12.2f}{dr:>12.2f}{sw:>9.2f}")

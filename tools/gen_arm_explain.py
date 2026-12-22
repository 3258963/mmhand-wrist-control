"""一页图讲清「力臂 = dl/dθ」：为什么它等于垂距、以及它和力矩 N·m 的关系。

四格：
  (a) 真实几何：用 wrist_model 的 pitch·C2 零位投影数画出来，转过 dθ 前后吃掉的绳长
  (b) 位移分解：挂点走 R·dθ，绳只认沿自身方向的分量 → 该分量 /dθ = 垂距 h⊥
  (c) 等效卷筒 + 单位：转 1 rad 收 h⊥ 米 → τ·dθ = F·dl → τ [N·m] = F [N] × h⊥ [m/rad]
  (d) 零位六条力臂 vs 挂点半径：力臂不是"离多远"，是"绳线离转轴多近"

输出：figs/wrist_arm_explained.png

用法：
    .venv\\Scripts\\python.exe -m tools.gen_arm_explain
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

import numpy as np  # noqa: E402

from tools._figbase import BLUE, GREEN, INK, MUTED, RED, plt  # noqa: E402
from wrist_model import PITCH, ROLL, SEG_PROJ_M, wrist_eval  # noqa: E402

CABLES = ("C1", "C2", "C3")
AXIS_COLOR = {ROLL: BLUE, PITCH: RED}


def _geom(axis: int, cable: int, theta_rad: float):
    """按代码口径算：v'、d、真段长 s、有效力臂 r（m）。"""
    u1, u2, v1, v2, h = SEG_PROJ_M[axis][cable]
    c, sn = math.cos(theta_rad), math.sin(theta_rad)
    vp1, vp2 = v1 * c - v2 * sn, v1 * sn + v2 * c
    d1, d2 = vp1 - u1, vp2 - u2
    s = math.hypot(d1, d2, h)
    return {
        "u": (u1, u2), "v": (vp1, vp2), "d": (d1, d2),
        "s": s, "r": (d1 * vp2 - d2 * vp1) / s,      # = −dl/dθ
        "R": math.hypot(vp1, vp2),                   # 挂点半径
    }


def _foot(u, v):
    """垂足与垂距：从转轴（原点）到绳线 u→v 的垂直距离。"""
    n = np.array(v, float) - np.array(u, float)
    n /= np.linalg.norm(n)
    A = np.array(u, float)
    feet = A + float((np.zeros(2) - A) @ n) * n
    return feet, float(np.linalg.norm(feet))


def panel_geom(ax):
    """(a) pitch·C2 零位：真实几何 + 转 10° 前后的绳长差。"""
    dth = math.radians(10.0)
    g0 = _geom(PITCH, 1, 0.0)
    g1 = _geom(PITCH, 1, dth)
    A = np.array(g0["u"]) * 1e3
    P0 = np.array(g0["v"]) * 1e3
    P1 = np.array(g1["v"]) * 1e3
    foot, hperp = _foot(A / 1e3, P0 / 1e3)
    foot = foot * 1e3
    hperp_mm = hperp * 1e3

    t = np.linspace(0, 2 * np.pi, 400)
    ax.plot(g0["R"] * 1e3 * np.cos(t), g0["R"] * 1e3 * np.sin(t),
            color="#dfe4ea", lw=1.0, ls="--", zorder=1)
    ax.plot([A[0], P0[0]], [A[1], P0[1]], color=INK, lw=2.0, zorder=3)
    ax.plot([A[0], P1[0]], [A[1], P1[1]], color=MUTED, lw=1.4, ls=":", zorder=3)
    ax.plot([0, foot[0]], [0, foot[1]], color=GREEN, lw=2.2, zorder=4)
    ax.plot([0, P0[0]], [0, P0[1]], color="#94a3b8", lw=1.0, zorder=2)
    ax.annotate("", xy=P0, xytext=P1,
                arrowprops=dict(arrowstyle="->", color=RED, lw=1.6,
                                shrinkA=0, shrinkB=0, connectionstyle="arc3,rad=0.25"))
    for p, name, off in ((A, "锚点 A（固定）", (-8, 3)), (P0, "挂点 P（随轴转）", (4, -10)),
                         (P1, "P′（转了 10°）", (3, 6))):
        ax.plot(*p, "o", ms=5, color=INK, zorder=5)
        ax.annotate(name, p, textcoords="offset points", xytext=off,
                    color=INK, fontsize=8.5)
    ax.plot(0, 0, "s", ms=6, color=INK, zorder=5)
    ax.annotate("转轴 O", (0, 0), textcoords="offset points", xytext=(-4, -18),
                color=INK, fontsize=8.5, ha="center")
    ax.annotate(f"h⊥ = {hperp_mm:.1f} mm\n(= dl/dθ)", foot / 2,
                textcoords="offset points", xytext=(-58, -30), color=GREEN,
                fontsize=9, fontweight="bold",
                arrowprops=dict(arrowstyle="-", color=GREEN, lw=0.8))
    ax.annotate(f"挂点半径 R = {g0['R'] * 1e3:.1f} mm", (0, 0),
                textcoords="offset points", xytext=(30, -46), color=MUTED,
                fontsize=8,
                arrowprops=dict(arrowstyle="-", color="#94a3b8", lw=0.8))
    dl = (g1["s"] - g0["s"]) * 1e3
    lin = -g0["r"] * dth * 1e3
    ax.set_title(f"(a) 转 10° 绳长实际变了 {dl:+.2f} mm（线性估计 h⊥·dθ = {lin:+.2f}）\n"
                 f"真实投影几何：wrist_model 的 pitch·C2 零位",
                 color=INK, fontsize=9.5, pad=6)
    ax.set_aspect("equal")
    ax.set_xlim(-12, 34)
    ax.set_ylim(-18, 34)
    ax.axis("off")


def panel_decompose(ax):
    """(b) 位移分解：R·dθ 的沿绳分量 = dθ·h⊥，比例就是 sinψ。"""
    h, L = 1.0, 2.0                      # 垂距、沿绳距离（示意单位）
    O = np.array([0.0, 0.0])
    H = np.array([0.0, h])
    P = np.array([L, h])
    R = math.hypot(L, h)

    ax.plot([-1.15, L + 1.15], [h, h], color=INK, lw=1.7, zorder=2)      # 绳
    ax.plot(*np.vstack([O, P]).T, color="#94a3b8", lw=1.1, ls="--", zorder=2)
    ax.plot(*np.vstack([O, H]).T, color=GREEN, lw=2.6, zorder=4)         # h⊥
    ax.plot([0, 0.15, 0.15], [h - 0.15, h - 0.15, h], color=MUTED, lw=0.9, zorder=3)

    dth = 0.5
    dP = dth * np.array([-h, L])         # dθ·ẑ×r，垂直于半径
    comp = np.array([-dth * h, 0.0])     # 沿绳分量：向左 = 收绳
    vert = dP - comp
    Pv = P + vert
    ax.annotate("", xy=P + dP, xytext=P,
                arrowprops=dict(arrowstyle="-|>", color=RED, lw=1.9,
                                shrinkA=0, shrinkB=0))
    ax.annotate("", xy=P + comp, xytext=P,
                arrowprops=dict(arrowstyle="-|>", color=GREEN, lw=3.0,
                                shrinkA=0, shrinkB=0))
    ax.plot([Pv[0], (P + dP)[0]], [Pv[1], (P + dP)[1]], color=RED, lw=0.9, ls=":")
    ax.plot([(P + comp)[0], Pv[0]], [h, Pv[1]], color=RED, lw=0.9, ls=":")

    for p in (O, H, P):
        ax.plot(*p, "o", ms=4.5, color=INK, zorder=6)
    ax.annotate("R", P / 2, textcoords="offset points", xytext=(-12, -12),
                color=MUTED, fontsize=10)
    ax.annotate("h⊥", (0, h / 2), textcoords="offset points", xytext=(-20, 0),
                color=GREEN, fontsize=10.5, fontweight="bold")
    ax.annotate("挂点圆周位移 R·dθ\n（与半径垂直）", P + dP / 2,
                textcoords="offset points", xytext=(10, -22), color=RED, fontsize=8.5)
    ax.annotate("沿绳分量 = dl = dθ·h⊥", P + comp / 2,
                textcoords="offset points", xytext=(-14, -40), color=GREEN,
                fontsize=9, fontweight="bold")
    ax.annotate("ψ", (L - 0.28, h - 0.16), fontsize=10, color=INK)
    ax.plot([0, -0.9], [0, 0], color="#dfe4ea", lw=0.8, zorder=0)
    ax.text(0.02, 2.62,
            "sinψ = h⊥ / R   →   dl = R·dθ·sinψ = dθ·h⊥\n"
            "圆周上走得再多也没用，只有沿绳那一条分量在收绳",
            fontsize=9, color=INK, va="top",
            bbox=dict(boxstyle="round,pad=0.3", fc="#f8fafc", ec="#dfe4ea"))
    ax.set_title("(b) 为什么是 sin：圆周位移里只有沿绳的那条边在拉绳", color=INK,
                 fontsize=9.5, pad=6)
    ax.set_aspect("equal")
    ax.set_xlim(-1.3, 3.5)
    ax.set_ylim(-0.9, 2.85)
    ax.axis("off")


def panel_drum(ax):
    """(c) 等效卷筒：转 1 rad 收 h⊥；力矩 = F·h⊥。"""
    r = 0.8
    t = np.linspace(0, 2 * np.pi, 300)
    ax.plot(r * np.cos(t), r * np.sin(t), color=INK, lw=1.6, zorder=3)
    ax.plot([0, 0], [-0.95, r + 0.1], color="#eef2f6", lw=0.9, zorder=0)
    ax.plot([-0.95, 1.1], [0, 0], color="#eef2f6", lw=0.9, zorder=0)
    ax.plot(0, 0, "s", ms=6, color=INK, zorder=4)
    # 顶部切绳 + 张力
    ax.plot([0.0, 1.5], [r, r], color=INK, lw=1.8, zorder=3)
    ax.annotate("", xy=(1.52, r), xytext=(1.15, r),
                arrowprops=dict(arrowstyle="-|>", color=RED, lw=2.0,
                                shrinkA=0, shrinkB=0))
    ax.text(1.5, r + 0.09, "F（绳张力）", color=RED, fontsize=8.5, ha="right")
    ax.plot([0, 0], [0, r], color=GREEN, lw=2.6, zorder=4)
    ax.text(0.06, r * 0.42, "h⊥", color=GREEN, fontsize=11, fontweight="bold")
    # 转过的角度楔形
    arc = np.linspace(0, 0.55, 40)
    ax.plot(0.26 * np.cos(arc), 0.26 * np.sin(arc), color=MUTED, lw=1.0, zorder=4)
    ax.text(0.29, 0.07, "dθ", color=MUTED, fontsize=8.5)
    ax.text(-0.92, r + 0.13, "转 dθ → 绳被收 h⊥·dθ", color=INK, fontsize=9)
    ax.text(-0.95, -0.98,
            "τ·dθ = F·dl      （同一个功的两种写法）\n"
            "τ = F·dl/dθ = F·h⊥\n"
            "单位：[N·m] = [N]·[m/rad]，rad = 1\n"
            "→ N·m 与 J 同量纲、不同物理量：力矩乘上 rad 才是能量",
            fontsize=8.8, color=INK, va="top", ha="left",
            bbox=dict(boxstyle="round,pad=0.35", fc="#f8fafc", ec="#dfe4ea"))
    ax.set_title("(c) 力臂 = 等效卷筒半径；力矩就是 F 乘它", color=INK,
                 fontsize=9.5, pad=6)
    ax.set_aspect("equal")
    ax.set_xlim(-1.2, 1.7)
    ax.set_ylim(-2.0, 1.05)
    ax.axis("off")


def panel_compare(ax):
    """(d) 零位六条力臂 vs 挂点半径：力臂不是距离。"""
    o = wrist_eval(0.0, 0.0)
    rows, arms, radii, colors = [], [], [], []
    for axis, name in ((ROLL, "roll"), (PITCH, "pitch")):
        for c in range(3):
            g = _geom(axis, c, 0.0)
            rows.append(f"{name}·{CABLES[c]}")
            arms.append(abs(o.r_m[axis][c]) * 1e3)
            radii.append(g["R"] * 1e3)
            colors.append(AXIS_COLOR[axis])
    y = np.arange(len(rows))
    ax.barh(y + 0.19, radii, height=0.34, color="#e2e8f0", edgecolor="#cbd5e1",
            label="挂点半径 R（离转轴多远）")
    ax.barh(y - 0.19, arms, height=0.34, color=colors, alpha=0.9,
            label="|力臂| = |dl/dθ|（真正决定力矩）")
    for i, (a, R) in enumerate(zip(arms, radii)):
        txt = f"{a:.2f} mm" if a < 1 else f"{a:.1f} mm"
        ax.text(max(a, R) + 1.2, i, txt, va="center", fontsize=8, color=INK)
    ax.set_yticks(y)
    ax.set_yticklabels(rows, fontsize=9)
    ax.set_xlabel("mm", color=INK, fontsize=9)
    ax.set_xlim(0, 74)
    ax.legend(fontsize=8, loc="lower right", framealpha=0.95)
    ax.set_title("(d) 力臂 ≠ 距离：roll·C1 离轴 18.2 mm，力臂只有 0.26 mm\n"
                 "（绳线几乎穿过转轴，怎么转都收不动绳）",
                 color=INK, fontsize=9.5, pad=6)
    ax.tick_params(colors=MUTED, labelsize=8.5)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="../../figs")
    args = ap.parse_args(argv)
    out = Path(args.out)
    if not out.is_absolute():
        out = (_REPO_ROOT / out).resolve()
    out.mkdir(parents=True, exist_ok=True)

    fig = plt.figure(figsize=(13.6, 10.2), dpi=160)
    panel_geom(fig.add_subplot(2, 2, 1))
    panel_decompose(fig.add_subplot(2, 2, 2))
    panel_drum(fig.add_subplot(2, 2, 3))
    panel_compare(fig.add_subplot(2, 2, 4))
    fig.suptitle("力臂为什么等于 dl/dθ：转过 dθ 的点在圆周上走 R·dθ，"
                 "绳子只认沿它自己方向的那一条分量\n"
                 "这条分量 ÷ dθ 恰好是转轴到绳线的垂距 h⊥ —— "
                 "而 h⊥ 就是力臂；τ = F·h⊥ 的单位 N·m 由此成立",
                 color=INK, fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    path = out / "wrist_arm_explained.png"
    fig.savefig(path, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"  {path}  {path.stat().st_size / 1024:.0f} KB")
    return 0


if __name__ == "__main__":
    sys.exit(main())

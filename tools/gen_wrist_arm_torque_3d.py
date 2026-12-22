"""手腕不同角度下的「力臂 / 力矩」3D 图三幅。

模型口径完全取 `wrist_model`（H7 镜像）：r = −dl/dθ（m），τ_轴 = Σ_i R[轴][i]·F_i。
不改几何、不改常数，只做可视化。

输出（默认 ../../figs）：
    wrist_arm_3d.png                  2×3 面板：两轴 × 三绳的有效力臂曲面
    wrist_torque_3d.png               2 面板：等张力 10 N 下 τ_roll/τ_pitch 曲面
    wrist_torque_vs_angle_force_3d.png 2 面板：τ(θ,F) 直线族，斜率即力臂

读法：
    · 图 1 的曲面高度就是力臂；过零处该绳对那一轴"不给力"；变号处该绳换向推。
    · 图 2 是图 1 逐点乘同一张力再求和 —— 力矩 = 力臂 × 张力，所以 τ 曲面是力臂
      曲面的线性组合，零点线就是"三绳等张力也不产生净力矩"的姿态。
    · 图 3 把 F 作为第三个轴拉开：每张薄面是一根绳的贡献，斜率就是它对那一轴的力臂；
      黑面是三绳合力矩。

用法：
    .venv\\Scripts\\python.exe -m tools.gen_wrist_arm_torque_3d
    .venv\\Scripts\\python.exe -m tools.gen_wrist_arm_torque_3d --out ../../figs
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
from matplotlib.colors import TwoSlopeNorm  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: E402,F401

from tools._figbase import BLUE, GREEN, INK, MUTED, RED, plt  # noqa: E402
from wrist_model import (  # noqa: E402
    LOW_PITCH_LIMIT_DEG,
    PITCH,
    RANGE_DEG,
    ROLL,
    wrist_eval,
)

CABLES = ("C1", "C2", "C3")
CABLE_COLORS = (BLUE, RED, GREEN)
AXES = ((ROLL, "roll"), (PITCH, "pitch"))

# pitch 下界画到 −20°：再往 −25° 走，C1 pitch 段从 7 mm 掉到 3.9 mm，力臂在 4° 内
# 陡掉 26 mm（−25° 时 −9.6 mm，−20° 时 −50.3 mm）。这段是 `wrist_model` 注释里
# 的 CAD 低置信区，画进来会在曲面上立一堵墙，误导读者。
PITCH_FLOOR_DEG = -20.0
NOTE = (f"pitch 只画到 {PITCH_FLOOR_DEG:+.0f}°：再往下 C1 段长从 7 mm 掉到 "
        f"{RANGE_DEG[PITCH][0]:+.0f}° 的 3.9 mm、力臂 4° 内陡掉 26 mm，"
        f"属模型标注的低置信区，不据此判读")


def sample_grid(n_roll: int = 41, n_pitch: int = 51):
    """在模型工作角范围上求值：返回 deg 网格 X,Y 与 r_m[轴][绳] 曲面 (ny,nx)。"""
    roll_deg = np.linspace(RANGE_DEG[ROLL][0], RANGE_DEG[ROLL][1], n_roll)
    pitch_deg = np.linspace(PITCH_FLOOR_DEG, RANGE_DEG[PITCH][1], n_pitch)
    X, Y = np.meshgrid(roll_deg, pitch_deg)
    R = np.zeros((2, 3, *X.shape))
    for j in range(n_pitch):
        for i in range(n_roll):
            out = wrist_eval(math.radians(roll_deg[i]), math.radians(pitch_deg[j]))
            if not out.math_valid:      # 数值退化点直接留 0，曲面这里不承载物理
                continue
            for ax, _ in AXES:
                for c in range(3):
                    R[ax, c, j, i] = out.r_m[ax][c]
    return X, Y, R


def torque_surface(R, forces):
    """τ[轴] = Σ_绳 r·F。forces 长度 3（N），返回 (2,ny,nx) 的 N·m。"""
    F = np.asarray(forces, dtype=float).reshape(1, 3, 1, 1)
    return (R * F).sum(axis=1)


def _style(ax, title):
    ax.set_xlabel("roll (deg)", color=INK, fontsize=8, labelpad=-1)
    ax.set_ylabel("pitch (deg)", color=INK, fontsize=8, labelpad=-1)
    ax.tick_params(labelsize=6.5, colors=MUTED)
    ax.set_title(title, color=INK, fontsize=9, pad=2)
    # 视角抬高：力臂曲面在 pitch 方向有 V 形折谷，平视会看成两张面
    ax.view_init(elev=38, azim=-62)


def _symmetric_norm(Z):
    v = float(np.max(np.abs(Z))) or 1.0
    return TwoSlopeNorm(vcenter=0.0, vmin=-v, vmax=v)


def fig_arms(X, Y, R, out: Path):
    """图 1：6 个曲面 = 2 轴 × 3 绳的有效力臂（mm）。"""
    fig = plt.figure(figsize=(14.6, 8.4), dpi=160)
    for col, (ax_id, ax_name) in enumerate(AXES):
        for c in range(3):
            ax = fig.add_subplot(2, 3, col * 3 + c + 1, projection="3d")
            Z = R[ax_id, c] * 1e3                              # mm
            ax.plot_surface(X, Y, Z, cmap="RdBu_r", norm=_symmetric_norm(Z),
                            rstride=1, cstride=1, linewidth=0,
                            antialiased=True, alpha=0.95)
            ax.contour(X, Y, Z, levels=[0.0], zdir="z",
                       offset=float(np.min(Z)), colors=INK, linewidths=0.9)
            _style(ax, f"{ax_name} 轴 · {CABLES[c]}    "
                       f"{Z.min():+.1f} … {Z.max():+.1f} mm")
            ax.set_zlabel("r (mm)", color=INK, fontsize=7.5, labelpad=-1)
            ax.tick_params(axis="z", labelsize=6, colors=MUTED)
    fig.suptitle("手腕有效力臂 r = −dl/dθ 随姿态变化（模型 wrist_model，mm）\n"
                 "高度 = 该绳对那一轴能给出的力臂：过底下黑线处不产生力矩，"
                 "变号后该绳换向推；力臂只取决于本轴角度，故曲面沿另一轴平直\n"
                 + NOTE,
                 color=INK, fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    path = out / "wrist_arm_3d.png"
    fig.savefig(path, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    return path


def fig_torque(X, Y, R, out: Path, force_n: float):
    """图 2：等张力 force_n 下两轴净力矩曲面（N·m）。"""
    F = (force_n,) * 3
    T = torque_surface(R, F)
    fig = plt.figure(figsize=(12.8, 5.8), dpi=160)
    for k, (ax_id, ax_name) in enumerate(AXES):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        Z = T[ax_id]
        ax.plot_surface(X, Y, Z, cmap="RdBu_r", norm=_symmetric_norm(Z),
                        rstride=1, cstride=1, linewidth=0,
                        antialiased=True, alpha=0.95)
        ax.contour(X, Y, Z, levels=[0.0], zdir="z",
                   offset=float(np.min(Z)), colors=INK, linewidths=1.0)
        arm_sum = R[ax_id].sum(axis=0) * 1e3                    # 合力臂 mm
        i_max = int(np.argmax(np.abs(Z)))
        j, i = np.unravel_index(i_max, Z.shape)
        _style(ax, f"τ_{ax_name}（三绳各 {force_n:g} N）  "
                   f"{Z.min():+.3f} … {Z.max():+.3f} N·m")
        ax.set_zlabel(f"$\\tau_{{ {ax_name} }}$ (N·m)", color=INK,
                      fontsize=8, labelpad=-1)
        ax.tick_params(axis="z", labelsize=6, colors=MUTED)
        ax.text2D(0.01, 0.99,
                  f"合力臂 Σr = {arm_sum.min():+.1f} … {arm_sum.max():+.1f} mm\n"
                  f"|τ| 最大在 {ax_name}={(X if ax_id == ROLL else Y)[j, i]:+.0f}°",
                  transform=ax.transAxes, fontsize=7, color=INK, va="top",
                  bbox=dict(boxstyle="round,pad=0.25", fc="white",
                            ec="#dfe4ea", alpha=0.9))
    fig.suptitle(f"等张力 {force_n:g} N 下的关节力矩：力矩 = 力臂 × 张力\n"
                 "曲面形状完全由力臂决定（张力只是统一缩放）；"
                 "黑色零线 = 三绳等张力也不产生净力矩的姿态",
                 color=INK, fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    path = out / "wrist_torque_3d.png"
    fig.savefig(path, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    return path


def fig_slope_fan(X, Y, R, out: Path, f_max: float = 25.0):
    """图 3：τ–F 直线扇。每根杆是一档角度下的 τ = 合力臂(θ)·F，斜率即合力臂。"""
    fig = plt.figure(figsize=(13.0, 6.0), dpi=160)
    for k, (ax_id, ax_name) in enumerate(AXES):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        if ax_id == ROLL:
            theta = X[0]                                   # roll deg
            arm = R[ROLL][:, int(np.argmin(np.abs(Y[:, 0]))), :].sum(axis=0)   # (nx,)
        else:
            theta = Y[:, 0]                                # pitch deg
            arm = R[PITCH][:, :, int(np.argmin(np.abs(X[0])))].sum(axis=0)     # (ny,)
        # 顶部包络：F = f_max 时的力矩 = f_max × 合力臂(θ)
        ax.plot(theta, np.full_like(theta, f_max), f_max * arm,
                color=INK, lw=1.6, zorder=12)
        # 五根杆：每根都是一条 τ–F 直线，斜率 = 该角度的合力臂
        for th in np.linspace(theta[0], theta[-1], 5):
            i = int(np.argmin(np.abs(theta - th)))
            a = arm[i]
            ax.plot([theta[i]] * 2, [0.0, f_max], [0.0, f_max * a],
                    color=plt.cm.coolwarm((a - arm.min()) / (np.ptp(arm) or 1.0)),
                    lw=2.2, zorder=11)
        # 斜率说明放 2D 角标，避免压在杆和包络线上
        ax.text2D(0.01, 0.99,
                  f"斜率 = 合力臂 Σr\nΣr = {arm.min() * 1e3:+.1f} … "
                  f"{arm.max() * 1e3:+.1f} mm/N",
                  transform=ax.transAxes, fontsize=7.5, color=INK, va="top",
                  bbox=dict(boxstyle="round,pad=0.25", fc="white",
                            ec="#dfe4ea", alpha=0.9))
        _style(ax, f"τ_{ax_name}(θ, F)：每根杆的斜率 = 合力臂 Σr_{ax_name}")
        ax.set_xlabel("roll (deg)" if ax_id == ROLL else "pitch (deg)",
                      color=INK, fontsize=8, labelpad=-1)
        ax.set_ylabel("F (N)", color=INK, fontsize=8, labelpad=-1)
        ax.set_zlabel(f"$\\tau_{{ {ax_name} }}$ (N·m)", color=INK,
                      fontsize=8, labelpad=-1)
        ax.tick_params(axis="z", labelsize=6, colors=MUTED)
        ax.view_init(elev=18, azim=-64)
    fig.suptitle("同一姿态、不同张力下的力矩：τ 对 F 是过零直线，斜率 = 合力臂\n"
                 "杆越陡力臂越大，杆倒向另一侧则合力臂变号；黑线 = F=25 N 的力矩包络\n"
                 + NOTE,
                 color=INK, fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    path = out / "wrist_torque_vs_angle_force_3d.png"
    fig.savefig(path, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    return path


def _selfcheck() -> None:
    """图的物理口径检查：r = −dl/dθ、τ = ΣrF、零位矩阵对得上文档。"""
    eps = 1e-6
    for ax_id, th in ((ROLL, math.radians(17.0)), (PITCH, math.radians(-9.0))):
        for c in range(3):
            def s(t):
                o = wrist_eval(t, 0.0) if ax_id == ROLL else wrist_eval(0.0, t)
                return o.s_m[ax_id][c], o.r_m[ax_id][c]
            (s_hi, _), (s_mid, r_mid), (s_lo, _) = s(th + eps), s(th), s(th - eps)
            assert abs(-(s_hi - s_lo) / (2 * eps) - r_mid) < 1e-7, "r ≠ −dl/dθ"
    o0 = wrist_eval(0.0, 0.0)
    assert abs(o0.r_m[ROLL][1] - (-22.04970101e-3)) < 1e-8, "零位 roll/C2 力臂不符文档"
    assert abs(o0.r_m[PITCH][0] - (-58.10461556e-3)) < 1e-8, "零位 pitch/C1 力臂不符文档"
    F = np.array([3.0, 4.0, 5.0])
    R = np.zeros((2, 3, 1, 1))
    for ax_id in (ROLL, PITCH):
        for i in range(3):
            R[ax_id, i, 0, 0] = o0.r_m[ax_id][i]
    T = torque_surface(R, F)
    for ax_id in (ROLL, PITCH):
        assert abs(T[ax_id, 0, 0] - sum(o0.r_m[ax_id][i] * F[i] for i in range(3))) < 1e-12
    print("selfcheck ok: r = -dl/dtheta, tau = sum(r*F), 零位矩阵与文档一致")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="../../figs")
    ap.add_argument("--force", type=float, default=10.0, help="图 2 的等张力 (N)")
    args = ap.parse_args(argv)

    out = Path(args.out)
    if not out.is_absolute():
        out = (_REPO_ROOT / out).resolve()
    out.mkdir(parents=True, exist_ok=True)

    X, Y, R = sample_grid()
    for path in (fig_arms(X, Y, R, out),
                 fig_torque(X, Y, R, out, args.force),
                 fig_slope_fan(X, Y, R, out)):
        print(f"  {path}  {path.stat().st_size / 1024:.0f} KB")

    o0 = wrist_eval(0.0, 0.0)
    print("  零位力臂 (mm)  roll : "
          + " ".join(f"{v * 1e3:+7.2f}" for v in o0.r_m[ROLL]))
    print("  零位力臂 (mm)  pitch: "
          + " ".join(f"{v * 1e3:+7.2f}" for v in o0.r_m[PITCH]))
    return 0


if __name__ == "__main__":
    _selfcheck()
    sys.exit(main())

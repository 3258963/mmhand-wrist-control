"""界面状态标记。显示的滞回区间不影响实际保护阈值。"""

from __future__ import annotations

import math

import wrist.ui.theme as AT
from wrist.control.position import (
    FLAG_FEEDBACK_CLAMPED,
    FLAG_GEOM_INVALID,
    FLAG_I_CLAMPED,
    FLAG_LOW_PITCH,
    FLAG_NONFINITE,
    FLAG_TARGET_CLAMPED,
)


def cable_state(v, fmin, fmax, stale=False, hyst=0.05):
    """单缆状态（chip/汇总共用，滞回一致）。返回 (state, html)。"""
    if stale or v is None or not math.isfinite(v):
        return "no_data", "<span style='color:#8b95a6'>\u26aa 无数据</span>"
    has_lo = fmin is not None and fmin > 0.0
    has_hi = fmax is not None and fmax > 0.0
    if has_hi and v > fmax + hyst:
        return "over", "<span style='color:#f87171;font-weight:700'>\U0001f534 过紧</span>"
    if has_lo and v < fmin - hyst:
        return "slack", "<span style='color:#fbbf24;font-weight:700'>\U0001f7e1 放松</span>"
    if not has_lo:
        return "normal", "<span style='color:#8b95a6'>— 未设 fmin</span>"
    return "normal", "<span style='color:#34d399;font-weight:700'>\U0001f7e2 正常</span>"


def rope_state(f_vals, fmin, fmax, recovery, hyst=0.05):
    """绳状态判定（使用绝对张力，只更新提示）。

    Args:
        f_vals: 三缆张力 [N]（绝对值）；None/长度≠3 → no_data
        fmin/fmax: 有效阈值（fmin≤0=跳过下界判定；fmax 非法=跳过上界）
        recovery: 恢复模式标志（True 且无过紧时显示 recovering）
        hyst: 滞回 [N]，防边界抖动（fmin−hyst 以上不算放松等）

    Returns:
        (state, text)：state ∈ no_data/over/slack/recovering/normal/unset
    """
    if f_vals is None or len(f_vals) != 3:
        return "no_data", "⚪ 无数据"
    if any(not math.isfinite(v) for v in f_vals):
        return "no_data", "⚪ 无数据"  # NaN 不得当正常
    if (
        isinstance(fmin, (int, float))
        and isinstance(fmax, (int, float))
        and fmin > 0.0
        and fmax > 0.0
        and fmax <= fmin
    ):
        return "unset", "⚠ 阈值非法"  # fmax≤fmin
    has_lo = isinstance(fmin, (int, float)) and fmin > 0.0
    has_hi = isinstance(fmax, (int, float)) and fmax > 0.0
    if not has_lo and not has_hi:
        return "unset", "未设阈值"
    if has_hi and any(v > fmax + hyst for v in f_vals):
        return "over", "🔴 过紧"
    if has_lo and any(v < fmin - hyst for v in f_vals):
        return "slack", "🟡 放松"
    if recovery:
        return "recovering", "🟡 恢复中"
    if not has_lo:
        return "normal", "🟢 正常（⚠未设 fmin，不判放松）"
    return "normal", "🟢 紧绳·正常"


def CHC(i: int) -> str:
    """C{i+1} 缆分类色（随主题）。"""
    return AT.T("channels")[i]


DIRECT_REJECT_NAMES = {
    0: "无",
    1: "状态不允许",
    2: "硬件不可控",
    3: "多圈未知",
    4: "事件队列满",
    5: "命令过期",
    6: "系统故障",
}
CL_FLAG_NAMES = (
    (FLAG_TARGET_CLAMPED, "目标钳制"),
    (FLAG_LOW_PITCH, "低pitch区"),
    (FLAG_FEEDBACK_CLAMPED, "反馈越界"),
    (FLAG_GEOM_INVALID, "几何无效"),
    (FLAG_NONFINITE, "输入无效"),
    (FLAG_I_CLAMPED, "积分饱和"),
)
STATE_NAMES = {
    0: "UNCONTROLLABLE",
    1: "IDLE",
    2: "RUN_FEEDBACK",
    4: "CALIBRATION_RUNNING",
    5: "READY",
    6: "RUN_DIRECT",
    7: "PAUSED",
    8: "ROPE_INIT_RUNNING",
    9: "RECOVERY_REQUIRED",
}

PALETTE = [
    "#e6194b",
    "#3cb44b",
    "#4363d8",
    "#f58231",
    "#911eb4",
    "#46f0f0",
    "#f032e6",
    "#bcf60c",
    "#fabebe",
    "#008080",
    "#9a6324",
    "#fffac8",
    "#800000",
    "#aaffc3",
    "#808000",
    "#ffd8b1",
    "#000075",
    "#a9a9a9",
]

"""腕部位置环（角度闭环）：θ* → 三个电机的绝对 counts 目标。纯函数，专为移植设计。

无任何 Qt / 串口 / 全局状态依赖；每个函数与 C 实现一一对应，
迁移到 STM32 时按函数逐行翻译即可（float 运算，无动态分配）。

## 生产中实际在跑的是哪一个

`mmhand_scope._cl_tick` 调的是 **`wrist_control_step_pid`**，参数为：

    feedforward=False, base_counts=实测, chord_from_fb=<界面「前馈」勾选>

也就是下面的**变体 C / 变体 B**。`wrist_control_step`（v1 的
`origin + gain·目标 + kp·error`）和 `wrist_control_step_model`（= ki=kd=0 的变体 A）
都只是**兼容旧调用与 golden 测试**的壳，生产路径已不再用。

## 三个变体（同一份代码，只差"锚在哪"）

    A 前馈+PID（feedforward=True，绝对式）
        out = origin + k·[L(θ*) − L(参考位姿)] + J(θ_fb)·δθ
        参考位姿必须是 origin 对应的那个实测位姿，否则稳态偏 θ_e/(1+kp)。

    B 纯 PID（feedforward=False，增量式）
        out = 实测 counts + J(θ_fb)·δθ
        没有"角度→绝对 counts"的映射，基准只能是实测位置。

    C PID + 弦前馈（feedforward=False + chord_from_fb=True，增量式）
        out = 实测 counts + k·[L(θ*) − L(θ_fb)] + J(θ_fb)·δθ
        每拍从**当前位姿**重算弦，所以 e=0 时 Δ=0，稳态不含模型误差。

    δθ = kp·e + ki·∫e·dt + kd·(−dθ_fb/dt)     [deg，关节角域]
    J_i = −k_i·R_i·(π/180)                      [counts/deg，自带硬件方向]

    变体 C 的三个代价（都已在 scope 里处理）：
      · 指令 = 实测 + Δ，磁编噪声 1:1 进指令 → 静止时靠死区 + 小步不发挡住；
      · 没有绝对锚点，编码器卡死会一直走 → 必须给累计行程上限（max_trim/soft_limit）；
      · 等效增益取决于舵机响应和采样时间。

## 位置领先量的近似模型

未饱和、无延时、忽略 I/D 时，可用 v ≈ SERVO_LEAD_GAIN_S * step 估计。
按 M27 的历史速度/误差中值 9.8 /s，100 Hz 下有 p ≈ 1 − 0.098·(k_ff+k_p)。
例如 kp=0.6、k_ff=0.3 时，p≈0.912。实际延时、缆绳弹性及不同电机的差异
均未计入，该估算只用于解释量级，不能用于判稳。

## 符号是"无关"的（不要假设 k 的符号）

`k` 的定义是 `Δcounts = k·Δl`：`k>0` ⇒ counts 增大是**放绳**，`k<0` ⇒ 收绳。
k 的符号 = 硬件收放方向，由台架点动判定。位置环**不假设**它是正是负：
`J_i = −k_i·R_i` 自带方向，所有变体的输出都随 k 的整体符号翻转。
位置环**不需要** `trim_sign`（那是给没有雅可比的三个力控模式用的），
但不变量仍然成立：`sign(trim_sign_i) = −sign(k_i)`，两者以同一次点动为准。

## 几何接口

`θ_model = θ_rel + δ`，全链只校正一次。角度接口一律 deg，rad 转换只在出口前一处。
本模块是**纯模型口径**：UI/硬件角 → 模型角的换号（`MODEL_AXIS_SIGN`）由调用方做。

## 对应 C 结构

    typedef struct {
        int32_t origin[3];        /* M27/M28/M29 使能起点 counts */
        float   k_counts_per_m[3];/* 收放系数，counts/m，符号=硬件方向 */
        float   zero_offset_deg[2];/* δr/δp：基线零位对应的模型角，deg */
        float   kp, ki, kd;       /* 关节角域 PID */
        float   deadband_deg, target_limit_deg, i_limit_deg, d_filter_alpha;
        float   max_step, max_step_roll, max_step_pitch, k_ff;
        int32_t soft_limit;
    } wrist_control_params_t;

    int wrist_control_step_pid_c(const wrist_control_params_t *p,
                                 const wrist_calib_t *calib,
                                 wrist_pid_state_t *st,
                                 float roll_deg, float pitch_deg,
                                 float roll_tgt_deg, float pitch_tgt_deg,
                                 float dt, uint8_t feedforward,
                                 const int32_t base_counts[3],
                                 int32_t out[3]);
"""

from __future__ import annotations

import math

from wrist_model import (
    LOW_PITCH_LIMIT_DEG,
    PITCH,
    RANGE_DEG,
    ROLL,
    wrist_eval,
)

MOTOR_COUNT = 3  # M27, M28, M29


class WristControlParams:
    """控制参数快照。每周期由调用方从 UI/配置读出并填充。

    ki/kd 只服务位置环（wrist_control_step_pid）；v1 与力控三模式不读它们。
    """

    __slots__ = (
        "origin", "gain_roll", "gain_pitch", "kp", "ki", "kd",
        "deadband_deg", "target_limit_deg", "soft_limit",
        "i_limit_deg", "d_filter_alpha", "max_step", "k_ff",
        "max_step_roll", "max_step_pitch", "cable_pi", "ff_axes", "ff_axis_gains",
    )

    def __init__(self):
        self.origin = [0] * MOTOR_COUNT
        self.gain_roll = [0.0] * MOTOR_COUNT
        self.gain_pitch = [0.0] * MOTOR_COUNT
        self.kp = 0.0
        self.ki = 0.0                  # 1/s，积分项（关节角域）
        self.kd = 0.0                  # s，微分项（作用在反馈上，见 wrist_control_step_pid）
        self.deadband_deg = 0.0
        self.target_limit_deg = 90.0
        self.soft_limit = 5000
        self.i_limit_deg = 25.0        # 积分项的等效角上限：|ki·∫e| ≤ 此值（防 windup）
        self.d_filter_alpha = 0.25     # 微分一阶低通系数（1=不滤；0=微分恒 0）
        self.max_step = 20.0           # 每拍步长上限 [counts]（调用方 clamp 用；law 不读）
        self.k_ff = 1.0                # 绳长前馈系数 0~1（只对 chord_from_fb 生效）
        self.max_step_roll = 0.0       # 分轴每拍限幅 [counts]，0=不限（用 max_step 兜底）
        self.max_step_pitch = 0.0
        self.cable_pi = None          # 可选，每缆按 Roll/Pitch 保存 (kp, ki)
        self.ff_axes = (True, True)   # 仅开关几何前馈，角度反馈仍工作
        self.ff_axis_gains = None     # 可选，增量式前馈的 (Roll 系数, Pitch 系数)


def clampf(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def clampi(v: int, lo: int, hi: int) -> int:
    return lo if v < lo else (hi if v > hi else v)


def shortest_angle_delta(cur_deg: float, base_deg: float) -> float:
    """最短角差，结果落在 (-180, 180]。"""
    return (cur_deg - base_deg + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------------------
# v2：解析模型前馈 + R 矩阵 P 校正（2026-10-25，追加实现，v1 保持原样）
# ---------------------------------------------------------------------------

# 状态标志（位掩码）。硬错误 = FLAG_NONFINITE / FLAG_GEOM_INVALID：
# 返回 out=None，调用方必须保持上一目标，不得发送 origin（会引起运动）。
FLAG_OK = 0
FLAG_TARGET_CLAMPED = 1 << 0    # 目标角被限幅/模型行程/低置信区钳制
FLAG_LOW_PITCH = 1 << 1         # 最终 pitch 目标 ≤ −24°（低置信区，进区即提示）
FLAG_FEEDBACK_CLAMPED = 1 << 2  # 反馈角被钳入模型行程
FLAG_GEOM_INVALID = 1 << 3      # 模型求值失败（段长退化/非有限）
FLAG_NONFINITE = 1 << 4         # 输入非有限
FLAG_I_CLAMPED = 1 << 5         # 积分项顶到 i_limit_deg（windup 保护生效，输出仍可用）


class WristPidState:
    """位置环 PID 状态（纯数据，可逐字段译成 C 静态结构）。

    - integ_deg：∫e dt（deg·s），按轴存；两轴共用同一组 ki/kd 增益；
    - d_filt_deg_s：一阶低通后的 −dθ_fb/dt（deg/s），微分**作用在反馈上**，
      这样改目标框不会砸出微分尖峰（目标阶跃只在 P 项上体现）；
    - prev_fb_deg / primed：上一拍反馈，首拍无微分。
    """

    __slots__ = ("integ_deg", "cable_integ_deg", "d_filt_deg_s", "prev_fb_deg", "primed")

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.integ_deg = [0.0, 0.0]
        self.cable_integ_deg = [[0.0, 0.0] for _ in range(MOTOR_COUNT)]
        self.d_filt_deg_s = [0.0, 0.0]
        self.prev_fb_deg = [0.0, 0.0]
        self.primed = False



class WristCalib:
    """腕部标定快照：每电机收放系数 k（counts/m，带符号）+ 模型零偏 δ（deg）。

    δ 语义：基线零位（PC angle_baseline）对应的模型角。θ_model = θ_rel + δ
    是全链唯一校正点；δ 只能来自机械基准，不得与几何系数一起拟合。
    """

    __slots__ = ("k_counts_per_m", "zero_offset_deg")

    def __init__(self, k_counts_per_m, zero_offset_deg):
        self.k_counts_per_m = [float(v) for v in k_counts_per_m]
        self.zero_offset_deg = [float(v) for v in zero_offset_deg]


# ---------- 卷筒几何（k 的来源，逐路） ----------
# k_i = COUNTS_PER_REV / (2π·r_i)   [counts/m]
# 2026-11-11 用户实测：M27(C1) r=6.0mm；M28(C2)/M29(C3) r=5.5mm。
# 只给**幅值**：符号是方向约定（k>0 ⇒ counts 增大=放绳），由台架点动定，
# 与半径无关。换卷筒/换线径后改这里 → 标定 json 与 UI 的"标称"提示跟着变。
COUNTS_PER_REV = 4096.0
SPOOL_RADIUS_M = (0.006, 0.0055, 0.0055)          # C1 / C2 / C3，米
K_NOMINAL_ABS = tuple(COUNTS_PER_REV / (2.0 * math.pi * r) for r in SPOOL_RADIUS_M)

# 「UI/硬件角」与「模型角」的逐路符号（2026-11-19 引入）。
#   模型角 = 本常量 × UI 角
#   +1 = 两者正方向一致；-1 = 相反（模型在该轴上是镜像的）
# **本模块是纯模型函数**，不自己用这个常量；换算由调用方做
# （mmhand_scope._cl_tick 传给 wrist_control_step_pid 的 roll 参数，
#   以及 _force_geo 求 R/n̂ 时）。这样单元测试仍是模型口径。
# 台架结论（2026-11-19）：位置环 roll 目标 −2° 却朝 +2° 走 → ROLL 取 −1；PITCH 已验证正确，保持 +1。
# 12 月 11 日 M27 直控记录的速度/位置误差中值。仅用于离线分析和界面提示。
SERVO_LEAD_GAIN_S = 9.8
MODEL_AXIS_SIGN = (-1.0, 1.0)         # (ROLL, PITCH)


def parse_wrist_calib(data):
    """解析 wrist_calib.json 内容 -> (WristCalib, None) | (None, 原因)。

    格式：{"version":1,"k_counts_per_m":[3 带符号],"zero_offset_deg":[2]（可缺省=0）}。
    校验：version==1、k 长度 3 且全部有限非零、δ 长度 2 且有限。
    不静默吞错：任何字段缺失/类型错/值非法都返回明确原因。
    """
    if not isinstance(data, dict):
        return None, "标定文件内容不是 JSON 对象"

    version = data.get("version")
    if version != 1:
        return None, f"version 不支持：{version!r}（需要 1）"

    def _finite_list(key, n):
        """取 key 字段 -> (list[float] | None, 原因 | None)。"""
        if key not in data:
            return None, f"缺少字段 {key}"
        vals = data[key]
        if not isinstance(vals, (list, tuple)) or len(vals) != n:
            return None, f"{key} 需为长度 {n} 的数组"
        try:
            out = [float(v) for v in vals]
        except (TypeError, ValueError):
            return None, f"{key} 含非数值"
        if not all(math.isfinite(v) for v in out):
            return None, f"{key} 含 NaN/Inf"
        return out, None

    k, err = _finite_list("k_counts_per_m", 3)
    if err:
        return None, err
    if any(v == 0.0 for v in k):
        return None, "k_counts_per_m 含 0：未标定或文件损坏"

    if "zero_offset_deg" in data:
        d, err = _finite_list("zero_offset_deg", 2)
        if err:
            return None, err
    else:
        d = [0.0, 0.0]
    return WristCalib(k, d), None


def wrist_control_step_pid(p: WristControlParams,
                           calib: WristCalib,
                           state: "WristPidState | None",
                           roll_deg: float,
                           pitch_deg: float,
                           roll_tgt_deg: float,
                           pitch_tgt_deg: float,
                           dt: float,
                           feedforward: bool = True,
                           base_counts=None,
                           roll_enabled: bool = True,
                           pitch_enabled: bool = True,
                           ref_roll_deg: float | None = None,
                           ref_pitch_deg: float | None = None,
                           chord_from_fb: bool = False,
                           measured_geometry: bool = False) -> tuple:
    """位置环一拍：可选模型前馈 + 关节角域 PID（经当前雅可比折算到 counts）。

    两种结构（同一份代码，只差基准）：

        A 前馈+PID（feedforward=True，绝对式）
            out = origin + k·[l(θ*) − l(ref)] + J(θ_fb)·δθ
        B 纯PID（feedforward=False，增量式）
            out = 实测 counts + J(θ_fb)·δθ
          ——没有"角度→绝对 counts"的映射，基准只能是实测位置（与三个力控模式
            同一个执行器语义：每拍从实测出发走一步）。
        C PID加前馈（feedforward=False + chord_from_fb=True，增量式 + 弦）
            out = 实测 counts + k·[l(θ*) − l(θ_fb)] + J(θ_fb)·δθ
          ——前馈每拍从**当前位姿**重算；e=0 时 Δ=0，稳态不含模型误差。

        δθ_A = kp·e + ki·∫e·dt + kd·(−dθ_fb/dt)         （关节角域，deg）
        J_i  = −k_i·R_i·(π/180)                          （counts/deg，自带硬件方向）

    Args:
        state: PID 状态；None = 旧接口（ki/kd 强制为 0、不读写状态，等价于纯 P）。
        dt: 本拍实际间隔（s），积分/微分用；state=None 时忽略。
        base_counts: 变体 B/C 的基准（实测电机 counts，3 个）；变体 A 忽略。
        ref_*: 变体 A 的前馈参考位姿；**必须是 origin 对应的那个实测位姿**。
        chord_from_fb: 变体 C 开关（仅 feedforward=False 时生效）：前馈改为按
            **反馈位姿**求弦 l(θ*)−l(θ_fb)，基准仍是 base_counts。缺省 False = 变体 B。

    Returns:
        (out[3] | None, flags)：硬错误（非有限/几何无效/基准缺失）时 out=None，
        调用方必须保持上一目标、不得发送 origin（会引起运动）。
    """
    ins = (roll_deg, pitch_deg, roll_tgt_deg, pitch_tgt_deg)
    if not all(math.isfinite(v) for v in ins):
        return None, FLAG_NONFINITE
    if (not all(math.isfinite(v) for v in calib.k_counts_per_m)
            or not all(math.isfinite(v) for v in calib.zero_offset_deg)):
        return None, FLAG_NONFINITE
    if ((ref_roll_deg is not None and not math.isfinite(ref_roll_deg))
            or (ref_pitch_deg is not None and not math.isfinite(ref_pitch_deg))):
        return None, FLAG_NONFINITE
    if not math.isfinite(dt) or dt < 0.0:
        return None, FLAG_NONFINITE
    if not feedforward:
        # 变体 B 没有绝对基准，必须由调用方给实测 counts（否则无从谈起"走一步"）。
        if (not isinstance(base_counts, (list, tuple))
                or len(base_counts) != MOTOR_COUNT
                or not all(math.isfinite(v) for v in base_counts)):
            return None, FLAG_NONFINITE

    flags = FLAG_OK
    dr, dp = calib.zero_offset_deg

    # 目标钳制：UI 限幅 ∩ 模型行程；pitch 抬底到低置信区边界 −24°。
    lim = p.target_limit_deg
    lo_r = max(-lim, RANGE_DEG[ROLL][0])
    hi_r = min(lim, RANGE_DEG[ROLL][1])
    lo_p = max(-lim, RANGE_DEG[PITCH][0])
    hi_p = min(lim, RANGE_DEG[PITCH][1])
    rt = clampf(roll_tgt_deg, lo_r, hi_r)
    pt = clampf(pitch_tgt_deg, lo_p, hi_p)
    if rt != roll_tgt_deg or pt != pitch_tgt_deg:
        flags |= FLAG_TARGET_CLAMPED
    if pt <= LOW_PITCH_LIMIT_DEG:
        pt = max(pt, LOW_PITCH_LIMIT_DEG)
        flags |= FLAG_LOW_PITCH

    # 混合模式已对实测姿态完成力封闭和行程校验，角度绳和复位绳使用相同的 R。
    # 纯位置环保持原反馈范围，两个模式的目标限幅均不变。
    rf, pf = roll_deg, pitch_deg
    if not measured_geometry:
        rf = clampf(roll_deg, RANGE_DEG[ROLL][0], RANGE_DEG[ROLL][1])
        pf = clampf(pitch_deg, RANGE_DEG[PITCH][0], RANGE_DEG[PITCH][1])
        if rf != roll_deg or pf != pitch_deg:
            flags |= FLAG_FEEDBACK_CLAMPED

    # deg → rad 仅此一处（目标/反馈/参考一并转换，θ_model = θ_rel + δ）。
    # 注意：本函数收的是**模型角**；UI/硬件角 → 模型角的换算在调用方
    # （mmhand_scope 用它自己的 MODEL_AXIS_SIGN）完成，这样本模块仍是纯模型函数。
    t_r = math.radians(rt + dr)
    t_p = math.radians(pt + dp)
    fb_r = math.radians(rf + dr)
    fb_p = math.radians(pf + dp)
    ref_r = math.radians((ref_roll_deg if ref_roll_deg is not None else 0.0) + dr)
    ref_p = math.radians((ref_pitch_deg if ref_pitch_deg is not None else 0.0) + dp)

    out_t = wrist_eval(t_r, t_p)
    out_ref = wrist_eval(ref_r, ref_p)
    out_fb = wrist_eval(fb_r, fb_p)
    if not (out_t.math_valid and out_ref.math_valid and out_fb.math_valid):
        return None, flags | FLAG_GEOM_INVALID

    e_roll = rt - rf
    e_pitch = pt - pf
    if -p.deadband_deg <= e_roll <= p.deadband_deg:
        e_roll = 0.0
    if -p.deadband_deg <= e_pitch <= p.deadband_deg:
        e_pitch = 0.0

    # ---- 关节角域 PID → 虚拟角修正 δθ（deg）----
    # state=None：旧接口，退化为纯 P（不读 ki/kd、不写状态）。
    if state is not None:
        # 微分作用在**反馈**上：−dθ_fb/dt，改目标框不会砸出微分尖峰。
        if state.primed and dt > 0.0:
            raw_d_r = -(rf - state.prev_fb_deg[0]) / dt
            raw_d_p = -(pf - state.prev_fb_deg[1]) / dt
        else:
            raw_d_r = 0.0
            raw_d_p = 0.0
        a = p.d_filter_alpha
        if a >= 1.0:
            state.d_filt_deg_s[0] = raw_d_r
            state.d_filt_deg_s[1] = raw_d_p
        elif a > 0.0:
            state.d_filt_deg_s[0] += a * (raw_d_r - state.d_filt_deg_s[0])
            state.d_filt_deg_s[1] += a * (raw_d_p - state.d_filt_deg_s[1])
        state.prev_fb_deg = [rf, pf]
        state.primed = True

    # 共用档只积一次；逐缆档各存两个积分，互相调整 Ki 不会改写另一缆的积分。
    gain_rows = p.cable_pi if p.cable_pi is not None else (((p.kp, p.ki),) * 2,)
    corrections = []
    i_cap = max(0.0, p.i_limit_deg)
    for i, gains in enumerate(gain_rows):
        integral = None
        if state is not None:
            integral = state.integ_deg if p.cable_pi is None else state.cable_integ_deg[i]
        correction = [0.0, 0.0]
        for axis, error, enabled in ((ROLL, e_roll, roll_enabled),
                                     (PITCH, e_pitch, pitch_enabled)):
            if not enabled:
                continue
            kp, ki = gains[axis]
            correction[axis] = kp * error
            if integral is not None:
                if ki > 0.0:
                    proposed = integral[axis] + error * dt
                    cap = i_cap / ki
                    integral[axis] = clampf(proposed, -cap, cap)
                    if integral[axis] != proposed:
                        flags |= FLAG_I_CLAMPED
                elif p.cable_pi is not None:
                    integral[axis] = 0.0
                correction[axis] += ki * integral[axis] + p.kd * state.d_filt_deg_s[axis]
        corrections.append(correction)

    out = [0] * MOTOR_COUNT
    d2r = math.pi / 180.0
    ff_roll = roll_enabled and p.ff_axes[ROLL]
    ff_pitch = pitch_enabled and p.ff_axes[PITCH]
    k_ff_roll, k_ff_pitch = p.ff_axis_gains or (p.k_ff, p.k_ff)

    # ---- 逐轴绳长差（给前馈用）----
    # 2.0/V3/V4 的单段几何把「整绳长」记在 `s_m[ROLL]`、`s_m[PITCH]` 恒为 0，
    # 所以 `s_m[PITCH]` 之差恒为 0 —— 分轴前馈会**静默失效**。
    # 正确做法：沿单轴走到目标、另一轴保持反馈处求一次值，取总长差。
    def _len_m(out_one, cable):
        return out_one.s_m[ROLL][cable] + out_one.s_m[PITCH][cable]

    _need_axis_probe = ff_roll or ff_pitch
    out_r_only = wrist_eval(t_r, fb_p) if (_need_axis_probe and ff_roll) else None
    out_p_only = wrist_eval(fb_r, t_p) if (_need_axis_probe and ff_pitch) else None
    for probe in (out_r_only, out_p_only):
        if probe is not None and not probe.math_valid:
            return None, flags | FLAG_GEOM_INVALID
    for i in range(MOTOR_COUNT):
        k_i = calib.k_counts_per_m[i]
        dth_r, dth_p = corrections[0 if p.cable_pi is None else i]
        # 分轴开关（2026-11-10）：关掉的轴从「前馈 + 校正」里整体剔除。
        # 旧实现只在 v1 把系数置零，模型路径照样用整张 R 和整段绳长，
        # 勾掉 ROLL环/PITCH环 毫无作用。
        if feedforward:
            dl = 0.0
            if ff_roll:
                dl += _len_m(out_r_only, i) - _len_m(out_ref, i)
            if ff_pitch:
                # roll 已到目标时再走 pitch，两段之和 = 总长差（对单段几何精确）
                dl += (_len_m(out_p_only, i) if out_r_only is None
                       else _len_m(out_t, i) - _len_m(out_r_only, i))
            base = p.origin[i] + k_i * dl
            delta_c = 0.0
            if roll_enabled:
                delta_c += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                delta_c += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            value = base + delta_c
        elif p.max_step_roll > 0.0 or p.max_step_pitch > 0.0:
            # 2026-11-23 分轴每拍限幅（方案 B）：把「前馈 + PI」按 ROLL / PITCH
            # 两轴拆开，各自钳到 ±max_step_roll / ±max_step_pitch（counts），
            # 再相加。0 = 该轴不单独限幅。外层仍可再用 max_step_f 兜底。
            dr = 0.0
            dp = 0.0
            if chord_from_fb:
                if ff_roll:
                    dr += k_ff_roll * k_i * (_len_m(out_r_only, i) - _len_m(out_fb, i))
                if ff_pitch:
                    _dlp = (_len_m(out_p_only, i) - _len_m(out_fb, i)
                            if out_r_only is None
                            else _len_m(out_t, i) - _len_m(out_r_only, i))
                    dp += k_ff_pitch * k_i * _dlp
            if roll_enabled:
                dr += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                dp += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            if p.max_step_roll > 0.0:
                dr = clampf(dr, -p.max_step_roll, p.max_step_roll)
            if p.max_step_pitch > 0.0:
                dp = clampf(dp, -p.max_step_pitch, p.max_step_pitch)
            value = float(base_counts[i]) + dr + dp
        elif chord_from_fb:
            # 变体 C：每拍从**当前位姿**重算弦（不是从起环的 ref），
            # 基准同样是本拍实测。e=0 时 dl=0，输出就是实测（原地保持）。
            dl_r = (_len_m(out_r_only, i) - _len_m(out_fb, i)) if ff_roll else 0.0
            if ff_pitch:
                # 先把 roll 走到目标、再走 pitch：两段之和 == 总长差（精确）
                dl_p = (_len_m(out_p_only, i) - _len_m(out_fb, i)
                        if out_r_only is None
                        else _len_m(out_t, i) - _len_m(out_r_only, i))
            else:
                dl_p = 0.0
            if k_ff_roll == k_ff_pitch:
                ff_counts = k_ff_roll * k_i * (dl_r + dl_p)
            else:
                ff_counts = k_i * (k_ff_roll * dl_r + k_ff_pitch * dl_p)
            base = float(base_counts[i]) + ff_counts
            delta_c = 0.0
            if roll_enabled:
                delta_c += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                delta_c += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            value = base + delta_c
        else:
            base = float(base_counts[i])
            delta_c = 0.0
            if roll_enabled:
                delta_c += -k_i * out_fb.r_m[ROLL][i] * (dth_r * d2r)
            if pitch_enabled:
                delta_c += -k_i * out_fb.r_m[PITCH][i] * (dth_p * d2r)
            value = base + delta_c
        if not math.isfinite(value):
            return None, flags | FLAG_NONFINITE
        out[i] = clampi(int(round(value)),
                        p.origin[i] - p.soft_limit,
                        p.origin[i] + p.soft_limit)
    return out, flags


def wrist_control_step_model(p: WristControlParams,
                             calib: WristCalib,
                             roll_deg: float,
                             pitch_deg: float,
                             roll_tgt_deg: float,
                             pitch_tgt_deg: float,
                             roll_enabled: bool = True,
                             pitch_enabled: bool = True,
                             ref_roll_deg: float | None = None,
                             ref_pitch_deg: float | None = None) -> tuple:
    """旧接口：模型绳长前馈 + P 校正（= ki=kd=0 的变体 A），行为逐位不变。

    保留给老调用点与 golden 测试（2026-11-10 起新代码用 wrist_control_step_pid）。

    ref_*：前馈参考位姿（与 roll_deg/pitch_deg 同一坐标系，δ 由函数内部再加）。
    缺省 None = 模型零位（δ），即"origin 对应零位姿态"的旧假设。
    **正确用法是传启动瞬间的实测位姿**：前馈算的是 origin→目标 的绳长增量，
    而 origin 记的是启动瞬间的电机计数，两者必须同一个姿态。若启动时读数
    不是 0 却按 0 算，稳态偏差 = −θ_e/(1+kp)（kp=0.6 时 0.625 倍，不是放大）。
    """
    return wrist_control_step_pid(
        p, calib, None, roll_deg, pitch_deg, roll_tgt_deg, pitch_tgt_deg,
        dt=0.0, feedforward=True,
        roll_enabled=roll_enabled, pitch_enabled=pitch_enabled,
        ref_roll_deg=ref_roll_deg, ref_pitch_deg=ref_pitch_deg)


def wrist_control_step(p: WristControlParams,
                       roll_deg: float,
                       pitch_deg: float,
                       roll_target_deg: float,
                       pitch_target_deg: float) -> list:
    """一拍控制律：前馈 + 误差 P 校正 + 双重限幅。

    out[i] = origin[i]
           + gain_roll[i] * roll_tgt_clamped
           + gain_pitch[i] * pitch_tgt_clamped
           + kp * (gain_roll[i] * err_roll + gain_pitch[i] * err_pitch)
    误差先过死区；目标角先过 ±target_limit；输出钳到 origin±soft_limit。
    """
    lim = p.target_limit_deg
    r_tgt = clampf(roll_target_deg, -lim, lim)
    p_tgt = clampf(pitch_target_deg, -lim, lim)

    e_roll = r_tgt - roll_deg
    e_pitch = p_tgt - pitch_deg
    if -p.deadband_deg <= e_roll <= p.deadband_deg:
        e_roll = 0.0
    if -p.deadband_deg <= e_pitch <= p.deadband_deg:
        e_pitch = 0.0

    out = [0] * MOTOR_COUNT
    for i in range(MOTOR_COUNT):
        value = (p.origin[i]
                 + p.gain_roll[i] * r_tgt
                 + p.gain_pitch[i] * p_tgt
                 + p.kp * (p.gain_roll[i] * e_roll
                           + p.gain_pitch[i] * e_pitch))
        out[i] = clampi(int(round(value)),
                        p.origin[i] - p.soft_limit,
                        p.origin[i] + p.soft_limit)
    return out


if __name__ == "__main__":
    # 自测：与实机验证过的四组用例一致。
    p = WristControlParams()
    p.origin = [1000, 2000, 3000]
    p.gain_roll = [50.0, 0.0, 30.0]
    p.gain_pitch = [0.0, -40.0, 30.0]
    p.kp = 0.6
    p.deadband_deg = 0.3
    p.target_limit_deg = 25.0
    p.soft_limit = 5000

    # 1) 前馈+P：实际 ROLL=1 目标 2 -> [1130, 2000, 3078]
    assert wrist_control_step(p, 1.0, 0.0, 2.0, 0.0) == [1130, 2000, 3078]
    # 2) 负系数 PITCH：实际 +1 目标 -1 -> M28 = 2088
    assert wrist_control_step(p, 1.0, 1.0, 2.0, -1.0)[1] == 2088
    # 3) 目标限幅：100° 被压到 25° -> M27 = 1000+1250+720 = 2970
    assert wrist_control_step(p, 1.0, 0.0, 100.0, 0.0)[0] == 2970
    # 4) 死区：误差 0.2°<0.3° -> 误差项为 0，M27 = 1100
    assert wrist_control_step(p, 1.8, 0.0, 2.0, 0.0)[0] == 1100
    # 5) 最短角差跨绕回点
    assert abs(shortest_angle_delta(-179.0, 179.0) - 2.0) < 1e-9

    # ---- v2 位置环两种结构自测 ----
    # 两种符号各测一遍：出厂标定是 k=+130380（counts↑=放绳），镜像 k<0 也必须对称。
    calib = WristCalib([130380.0] * 3, [0.0, 0.0])
    calib_neg = WristCalib([-130380.0] * 3, [0.0, 0.0])
    q = WristControlParams()
    q.origin = [0, 0, 0]
    q.kp, q.ki, q.kd = 0.6, 0.0, 0.0
    q.deadband_deg = 0.3
    q.target_limit_deg = 25.0
    q.soft_limit = 2_000_000

    st = WristPidState()
    # A) 前馈+PID：误差为 0 且参考=当前 ⇒ 输出就是 origin（无零位漂移）
    out_a, fl_a = wrist_control_step_pid(q, calib, st, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert out_a == [0, 0, 0] and fl_a == FLAG_OK, (out_a, fl_a)
    # B) 纯 PID：误差为 0 ⇒ 输出 = 实测基准（原地保持）
    base = [100, 200, 300]
    out_b, fl_b = wrist_control_step_pid(q, calib, st, 0.0, 0.0, 0.0, 0.0, 0.01,
                                         feedforward=False, base_counts=base)
    assert out_b == base, out_b
    # C) 纯 PID：ROLL 目标 +1° ⇒ 输出**随 k 的符号整体翻转**。
    #    ⚠ 只能断言"翻转"，不能断言"往正方向走"：每个缆往哪边走由 J_i = −k_i·R_i
    #    共同决定，而 R 的符号随几何版本变（V4 下 C2 的 roll 力臂是 +0.0317，
    #    1.0 几何是 −0.0220 —— 符号相反，写死方向会随每次换几何而挂）。
    out_c, _ = wrist_control_step_pid(q, calib, st, 0.0, 0.0, 1.0, 0.0, 0.01,
                                      feedforward=False, base_counts=base)
    out_c2, _ = wrist_control_step_pid(q, calib_neg, st, 0.0, 0.0, 1.0, 0.0, 0.01,
                                       feedforward=False, base_counts=base)
    moved = [i for i in range(MOTOR_COUNT) if out_c[i] != base[i]]
    assert moved, f"ROLL 目标 +1° 应当动至少一根缆，实际 {out_c}"
    for i in moved:
        assert (out_c[i] - base[i]) * (out_c2[i] - base[i]) < 0, (
            f"cable {i} 在 k 换号后没有跟着翻转：{out_c} vs {out_c2}")
    # D) 积分：恒定 1° 误差下 ∫e 增长，修正量随之变大（用绝对位移比较，方向随 k）
    st.reset()
    o1, _ = wrist_control_step_pid(q, calib, st, 0.0, 0.0, 1.0, 0.0, 0.01,
                                   feedforward=False, base_counts=base)
    q.ki = 5.0
    for _ in range(20):
        o2, _ = wrist_control_step_pid(q, calib, st, 0.0, 0.0, 1.0, 0.0, 0.01,
                                       feedforward=False, base_counts=base)
    assert abs(o2[1] - base[1]) > abs(o1[1] - base[1]) * 1.5, (o1, o2)
    # E) 积分钳位：把 ki 拉到很大，|ki·∫e| 不会超过 i_limit_deg
    q.ki = 1000.0
    for _ in range(200):
        wrist_control_step_pid(q, calib, st, 0.0, 0.0, 25.0, 0.0, 0.01,
                               feedforward=False, base_counts=base)
    assert abs(q.ki * st.integ_deg[0]) <= q.i_limit_deg + 1e-9, st.integ_deg

    # ---- 变体 C：PID加前馈（增量式 + 每拍重算弦） ----
    q.kp, q.ki, q.kd = 0.0, 0.0, 0.0
    st.reset()
    # F) 误差 0 ⇒ 弦 = 0、δθ = 0 ⇒ 输出就是实测基准（原地保持）
    out_c0, fl_c0 = wrist_control_step_pid(
        q, calib, st, 0.0, 0.0, 0.0, 0.0, 0.01,
        feedforward=False, base_counts=base, chord_from_fb=True)
    assert out_c0 == base and fl_c0 == FLAG_OK, (out_c0, fl_c0)
    # G) kp=0 ⇒ 单拍位移精确等于弦 k·[l(θ*)−l(θ_fb)]（不是切线 J·e）
    out_cc, _ = wrist_control_step_pid(
        q, calib, st, 0.0, 0.0, 2.0, 0.0, 0.01,
        feedforward=False, base_counts=base, chord_from_fb=True)
    m_t = wrist_eval(math.radians(2.0), 0.0)
    m_f = wrist_eval(0.0, 0.0)
    exp_cc = [int(round(base[i] + calib.k_counts_per_m[i]
                        * (m_t.s_m[ROLL][i] - m_f.s_m[ROLL][i])))
              for i in range(MOTOR_COUNT)]
    assert out_cc == exp_cc, (out_cc, exp_cc)
    # H) 变体 C 同样要实测基准：缺 base_counts 直接硬错误
    out_cn, fl_cn = wrist_control_step_pid(
        q, calib, st, 0.0, 0.0, 2.0, 0.0, 0.01,
        feedforward=False, base_counts=None, chord_from_fb=True)
    assert out_cn is None and fl_cn & FLAG_NONFINITE, (out_cn, fl_cn)

    print("wrist_control_law 自测全部通过")


"""三个力控模式共用的执行器 + 力矩模式的分配入口 —— 纯函数，无 UI/串口依赖。

## 一拍里的实际数据流（与代码逐行对应）

    力矩模式：  τ* ──[tau_trim_step 慢积分修正]──▶ τ_cmd
                    ──[TDA = 调用方传进来的 tda_solver]──▶ f_d[3]
    张力模式：  f_d = 界面三缆目标（跳过 TDA）
    张紧模式：  f_d = t*·n̂（跳过 TDA，实现在 mmhand_scope._cl_tick_tight）

三条路汇合到同一个执行器（`_incr_step`）：

        e_i   = f_d_i − f_meas_i                        （|e|≤deadband → 0）
        Δstep = clamp(kp·e + clamp(ki·I, ±i_term_lim) + D + FF, ±max_step)
        trim_i = trim_sign[i] · round(resid_i + Δstep)  （小数残差进位）
        调用方下发：target_i = **实测位置**_i + trim_i

## 改代码前必读：这些已经**不存在**了

* **力矩 P 外环**（`u = Kp_τ(τ_d−R·f) + ∫`）：2026-11-18 删除。TDA 的 f_d 本来就准、
  内环跟得上，外环只在"内环还没跟上"的窗口里过度纠正 —— 实测 `Kp=20,Ki=10` 时
  51% 的拍 α<1、摆动 0.075 N·m，关掉只有 0.0038。
* **`trim_gain` 单旋钮**（P=I 同值）：2026-11-19 删除。`S·50=2.32` 越界（本机
  `S≈0.046 N/count`，理想对象要求 `S·k_p < 2`），实测 50 Hz 极限环。现在 P/I 分开。
* **速度阻尼**（用舵机回传 `Present Speed` 做 `−kd·v`）：已删除，换成误差微分 D。
* 条件积分与积分限幅同时生效。饱和期间只允许有助于退出饱和的积分。
* `WristForceV2Params.kp/ki` **保留但 control law 不读**（历史占位，见类注释）。

## 力矩修正（`tau_trim_step`）的位置

它**不在本模块的循环里**：调用方（`mmhand_scope._cl_tick_force`）先算
`τ_cmd = τ* + I`，再作为 `tau_d` 传进来吃 TDA。所以本模块看到的 `tau_d`
**可能已经含修正量**；物理饱和时调用方抑制继续加深饱和的积分。

## 方向符号

`trim_sign[i]`：counts 增大时该缆张力 增=+1 / 减=−1（逐电机，台架点动判向后写入）。
不变量：`sign(trim_sign_i) = −sign(k_i)`。**错填 = 正反馈飞车**，故无默认值可瞒。

## 安全语义（调用方必须实现）

    (None, FORCE_STALE)        → 冻结：不更新 trim、不发新命令
    (None, FORCE_OVERLOAD)     → 调用方必须立即停闭环
    (None, FORCE_SENSOR_FAULT) → 读数物理不可能（< F_SENSOR_MIN_N），立即停闭环
    小负值（零点漂移/松绳）     → 钳 0 继续控（松绳提示由张力守卫 TENSION_SLACK 负责）

## 对应 C 结构（字段与 Python 类一一对应）

    typedef struct {
        float tau_d[2];          /* 期望关节力矩 N·m（可能已含慢积分修正） */
        float preload_n;         /* 预紧**下限** N（不是设定值，TDA 会往上抬） */
        float kp_inner, ki_inner;        /* 张力误差→counts/拍，P/I 分离 */
        float kp3_inner[3], ki3_inner[3];/* 逐缆覆盖；NULL=用标量 */
        float kd, kd3[3];                /* 误差微分 [s]，0=纯 PI */
        float reverse_reset_n;   /* 换向清积分门槛 [N]，0=关闭 */
        int8_t trim_sign[3];     /* trim→张力方向 ±1：+1=counts增⇒张力增 */
        float max_trim;          /* 相对进入点的累计行程上限 counts（调用方夹） */
        float max_step, max_step3[3];    /* 每拍位置增量上限 counts */
        float i_term_lim, i_term_lim3[3];/* 积分**输出**上限 counts；状态上限=本值/ki */
        float f_max, f_min;      /* 硬过载 / 松绳 N */
        float deadband;          /* 张力死区 N（不是力矩死区） */
        float r_m[2][3];         /* 当前姿态力臂 m/rad */
        float null_dir[3];       /* 正零空间方向 */
    } wrist_force_v2_params_t;

    typedef struct {                     /* IncrPiState，三力控模式共用 */
        float integ[3], resid[3];
        float e_prev[3], d_filt[3];
        int8_t e_side[3];
        float p_counts[3], i_counts[3], d_counts[3], ff_counts[3];  /* 仅观测 */
        float tgt_prev[3];               /* 上一拍目标，算 Δf* 前馈用 */
        uint8_t tgt_prev_valid;
    } wrist_incr_pi_state_t;
"""
from __future__ import annotations

import math

FORCE_OK = 0
FORCE_STALE = 1 << 0        # 样本过期/缺失：冻结
FORCE_OVERLOAD = 1 << 1     # 任一缆 f > f_max：调用方停闭环
FORCE_TDA_INFEASIBLE = 1 << 3  # TDA 不可行（无零空间/预紧超界）
FORCE_SENSOR_FAULT = 1 << 4    # 张力读数物理不可能（< F_SENSOR_MIN_N）：停闭环

# 2026-11-23：负张力超过这个量级就不是"零漂/松绳"，而是**传感器或通道坏了**
# （现场实测 C2 报 −396.65 N 并长期冻结）。以前的做法是 `max(0, f)` 钳 0 继续控，
# 于是误差恒为正 → 每拍满步收绳，永不收敛，也没有任何保护。
F_SENSOR_MIN_N = -2.0
FORCE_NO_NULL = 1 << 6
STALE_MS = 100.0

# ---------- 张力环的"力单位"常数（2026-11-11 用户实测 / 定案） ----------
# 单位换换算链：k[counts/m] ÷ 1000 = counts/mm；1 count 的力变化 = K/counts_per_mm。
# 用户给的等效刚度（电机走 1mm 读 Δf）：K = 5.5 N/mm。
# 卷筒 r = 6/5.5/5.5 mm → k = 108650/118527/118527 counts/m（见 wrist_control_law）。
#
# ⚠ 本常量目前**只作文档参照**，代码里没有任何地方读它（内环增益 kp/ki 由界面直接给、
#   单位是 counts/N，不经过 S 折算）。要按 S 反推增益时用它，但别以为它参与了运算。
# ⚠ S 的实测方法（Q5 待复核）：电机使能保持，给某缆 +100 counts，读 Δf，S = Δf/100。
#   开环/闭环两种测法差得多，`K=5.5` 是闭环口径。
ROPE_STIFFNESS_N_PER_MM = 5.5
# 积分贡献的钳制（counts）——本文件里只是**缺省值**，真正的值由界面「积分上限」给。
#
# 历史：2026-11-14 曾关闭（`ENABLED=False`，理由是"绳子有松绳/紧绳两态，同一个 count
# 含义不同"）；2026-11-20 用户改回**开启**并在界面暴露数值，默认 5 counts。
# 2026-11-27 界面默认抬到 20 counts。
#
# 步长、行程与积分贡献分别受限。
#
# 5 counts ≈ 0.23 N 的"偏置能力"：够压住摩擦/迟滞的稳态差，又不至于在误差≈0 时把
# 输出顶满（40 就会顶满：raw = 15·0.02 + 40 > max_step=20）。
# 同一数值**同时**是两道闸：贡献上限 5 counts、状态上限 5/ki（N·s）。
TENSION_I_TERM_LIM_ENABLED = True
TENSION_I_TERM_LIM_COUNTS = 5.0


def tension_i_term_lim_counts(*_ignored) -> float:
    """积分贡献的缺省钳制值（counts）。

    `ENABLED=False` 时返回 0，调用方（`WristTensionParams`/`WristForceV2Params`/
    `WristTightParams` 的 `__init__`）会退回 `max_trim`（≈不限）。
    现在 `ENABLED=True`，所以缺省 5.0；但**实际生效值来自界面「积分上限」框**
    （`mmhand_scope._tension_i_term_lim`，默认 20），本函数只是兜底。

    保留 `*_ignored` 只为兼容旧调用点（曾传 k_list / kp，现已无意义）。
    """
    return TENSION_I_TERM_LIM_COUNTS if TENSION_I_TERM_LIM_ENABLED else 0.0


# ---------- 误差微分 D 项（2026-11-25 用户要求；取代旧的"速度阻尼"） ----------
# 为什么需要：张力内环的被控对象**不是纯积分器** —— 舵机对「位置领先量」的速度响应
# 有约 75 ms 滞后（固件实测「领先 20 c ≈ 267 c/s」，即 K_servo ≈ 13.35 /s）。
# 于是闭环是二阶，阻尼比 ζ = 1/(2√(S·kp))，Kp 越大越快也越振：
#     kp=15 → ζ=0.60；kp=40 → ζ=0.35（欠阻尼，环振）
#
# ⚠ 别再用本注释旧版本里的设计式 `kd = (2ζ·T_A·K·√(S·kp) − 1)/K`：
#   那是**速度阻尼**（`−kd·v`）口径的式子。换成误差微分（`+kd·ė/Δt`）后量纲不同，
#   需要 `kd_new = kd_old / S`，两者差约 1/S ≈ 21.6 倍。而 kp≈15 时 ζ 已有 0.60，
#   D 项只能小幅修正 —— 现场只能试，不能按式子算（见 docs/公式总表 E5/E6）。
#
# 原料：`tension_d_err_counts` 对**误差**做差分 + 一阶低通（α=0.3，τ≈30 ms）。
# 不再用舵机回传的 `Present Speed`：那套速度阻尼已删除，单位/符号猜错会变成
# 正反馈放大，维护成本不划算。
#
# D 项硬上限：|kd·ė| ≤ 本系数 × max_step。单位猜错或转速突变时最多吃掉这么多权限，
# 不会把输出整个顶反——"猜错也不失控"的保险。
D_TERM_MAX_FRAC = 0.8


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and math.isfinite(v)


def tension_d_err_counts(kd: float, e_now: float, e_prev: float,
                         dt: float, max_step: float,
                         d_filt_prev: float = 0.0,
                         alpha: float = 0.3) -> tuple:
    """**误差微分 D**（标准 PID 的 D 项，2026-11-25 用户要求）。

        D_raw  = (e_k − e_{k−1}) / dt          # 误差的变化率 [N/s]
        D_filt = α·D_raw + (1−α)·D_filt_prev   # 一阶低通，防张力噪声放大
        D      = clamp(kd · D_filt, ±0.8·max_step)   # [counts]

    符号：调用方把它**加**到 `kp·e + clamp(ki·I, ±i_term_lim)` 上（标准 PID）。
    误差在减小（接近目标）时 `ė<0` → D 为负 → 自动"刹车"，所以 `+` 就是阻尼。

    为什么必须低通：`dt=10 ms`、张力有 ~0.01 N 量化噪声 ⟹ `ė` 噪声 ~1 N/s，
    不滤波的 D 会把舵机抖成嗡嗡响。

    ⚠ `kd` 的量纲是 [s]（乘在 ė 上得 counts），与旧"速度阻尼"的 kd 不是同一个数，
    两者差 1/S ≈ 21.6 倍（见模块头 D 项注释）。现场只能试。

    Args:
        kd: 微分增益 [s]；`0` = 关闭
        e_now / e_prev: 本拍/上一拍误差 [N]
        dt: 拍周期 [s]
        max_step: 本拍限幅 [counts]（D 绝对值被 `D_TERM_MAX_FRAC·max_step` 夹住）
        d_filt_prev: 上一拍滤波后的 ė（**滤波状态，调用方保存**）
        alpha: 低通系数（0.3 → τ≈3 拍 ≈30 ms）

    Returns:
        `(d_counts, new_d_filt)`；非法输入/`kd≤0` → `(0.0, 0.0)`。
    """
    if not (_finite(kd) and _finite(e_now) and _finite(e_prev)
            and _finite(dt) and _finite(max_step) and _finite(d_filt_prev)):
        return 0.0, 0.0
    if kd <= 0.0 or dt <= 0.0 or max_step <= 0.0:
        return 0.0, 0.0
    raw = (e_now - e_prev) / dt
    a = min(1.0, max(0.0, alpha))
    d_filt = a * raw + (1.0 - a) * d_filt_prev
    lim = D_TERM_MAX_FRAC * max_step
    return max(-lim, min(lim, kd * d_filt)), d_filt


def _sample_prelude(f_n, age_ms: float, dt: float, f_max: float):
    """先查各有效通道过载，再区分断线、故障与轻微零漂。"""
    if (not isinstance(f_n, (list, tuple)) or len(f_n) != 3
            or not _finite(age_ms) or not 0.0 <= age_ms <= STALE_MS
            or not _finite(dt) or dt <= 0):
        return None, FORCE_STALE
    if any(_finite(v) and v > f_max for v in f_n):
        return None, FORCE_OVERLOAD
    if not all(_finite(v) for v in f_n):
        return None, FORCE_STALE
    if any(v < F_SENSOR_MIN_N for v in f_n):
        return None, FORCE_SENSOR_FAULT
    return [max(0.0, v) for v in f_n], FORCE_OK


def _check_common(kp, ki, trim_sign, max_trim, max_step, f_max, deadband,
                  i_term_lim):
    """三个 params 类共用的字段校验 + 归一化（2026-11-19 抽出，原来三份逐字重复）。

    返回归一化后的
    `(kp, ki, trim_sign, max_trim, max_step, f_max, deadband, i_term_lim)`；
    `i_term_lim=None` 时回退到 `max_trim`（= 不钳制）。
    各 params 类各自特有的字段（f_target / t_target / f_min / null_dir / tau_d…）
    仍由各自的 `__init__` 检查。
    """
    for name, v in (("kp", kp), ("ki", ki)):
        if not _finite(v) or v < 0.0:
            raise ValueError(f"{name} 需为非负有限数")
    if (not isinstance(trim_sign, (list, tuple)) or len(trim_sign) != 3
            or any(v not in (-1, 1) for v in trim_sign)):
        raise ValueError("trim_sign 需为长度 3 的 ±1 数组")
    for name, v in (("max_trim", max_trim), ("max_step", max_step),
                    ("f_max", f_max)):
        if not _finite(v) or v <= 0.0:
            raise ValueError(f"{name} 需为正数")
    if not _finite(deadband) or deadband < 0.0:
        raise ValueError("deadband 需为非负有限数")
    if i_term_lim is not None and (not _finite(i_term_lim) or i_term_lim < 0.0):
        # 2026-11-20：允许 0 —— 语义是"关闭积分"（纯 P），界面「积分上限」填 0 即此意。
        raise ValueError("i_term_lim 需为非负有限数")
    return (float(kp), float(ki), [float(v) for v in trim_sign],
            float(max_trim), float(max_step), float(f_max), float(deadband),
            float(i_term_lim) if i_term_lim is not None else float(max_trim))


def _incr_step(e_i: float, integ_i: float, resid_i: float,
               kp: float, ki: float, dt: float,
               max_step: float, i_term_lim: float,
               d_term: float = 0.0, ff_term: float = 0.0) -> tuple:
    """增量式 PI 基元（三力控模式统一执行器，**唯一**一处在算步长）。

        I      = clamp(∫e·dt, ±i_term_lim/ki)              # 状态上限，每拍都夹
        I_term = clamp(ki·I, ±i_term_lim)                  # 输出上限（counts）
        raw    = kp·e + I_term + d_term + ff_term
        du     = clamp(raw, ±max_step)                     # 本拍步长 [counts]
        step   = round(resid + du)；resid -= step          # 小数残差进位

    综合 PID 和前馈输出判断饱和，允许反向积分解饱和。

    `d_term` 由调用方算好（`tension_d_err_counts`，对**张力误差**微分 + 一阶低通）；
    `ff_term` 是目标速度前馈（目前只有张力模式传非 0）。两者都传 0 时与纯 PI 逐位一致。

    Args:
        e_i: 本拍张力误差 [N]（已过死区）
        integ_i: 积分状态 [N·s]；`ki=0` 时被强制钳成 0（纯 P）
        resid_i: 小数残差 [counts]，跨拍保留
        kp: 比例增益 [counts/N]（逐缆的值由调用方挑好再传，本函数不知道缆号）
        ki: 积分增益 [counts/(N·s)]
        dt: 拍周期 [s]
        max_step: 每拍步长上限 [counts]
        i_term_lim: 积分**输出**上限 [counts]；`0` = 关闭积分（纯 P）
        d_term / ff_term: 已算好的附加项 [counts]

    Returns:
        (新integ, 新resid, 本拍整数步长) —— 步长**不带方向**，
        方向由调用方乘 `trim_sign[i]`。
    """
    lim_state = (i_term_lim / ki) if ki > 0.0 else 0.0
    if ki > 0.0:                               # 状态上限：每拍都夹，不看是否积分
        integ_i = max(-lim_state, min(lim_state, integ_i))
    i_term = max(-i_term_lim, min(i_term_lim, ki * integ_i))
    # `d_term`：**误差微分 D**（标准 PID，加成对比项）
    raw = kp * e_i + i_term + (d_term if d_term else 0.0) + (ff_term if ff_term else 0.0)
    du = max(-max_step, min(max_step, raw))
    if ki > 0.0 and (abs(raw) < max_step or raw * e_i < 0.0):
        integ_i += e_i * dt
        integ_i = max(-lim_state, min(lim_state, integ_i))
    resid_i += du
    step = int(round(resid_i))
    resid_i -= step
    return integ_i, resid_i, step


def length_ff_counts(k_list, length_m, length_ref_m, gain=1.0) -> list:
    """**绳长前馈**：位姿变化导致的绳长增量 → 电机 counts（三力控模式共用）。

        ff_i = gain · k_i · [L_i(θ_now) − L_i(θ_ref)]

    为什么需要：力控环的输出是 `target = 实测 + step`，step 由张力误差决定。
    腕一转动，绳长需求立刻变（10° 的 pitch 就是 C2/C3 各 ~7.8 mm ≈ 930 counts），
    而张力误差要等**张力真的变了**才出现 —— 这一拍已经晚了。
    绳长前馈把这个"位姿已知的几何变化"直接算成 counts 提前补上，
    张力 PI 只需要处理剩下的（摩擦/模型误差/外载）。

    上位机将上一笔成功写出的指令对应的绳长作为参考。输出已是电机坐标，
    直接加到 PI 的电机步长。因目标始终相对实测更新，保持姿态时增量应归零。

    Args:
        k_list: 三路收放系数 [counts/m]，带符号（`calib.k_counts_per_m`）
        length_m: 本拍总绳长 [m]，3 元（`wrist_eval().s_m[ROLL] + s_m[PITCH]`）
        length_ref_m: 上次补偿参考的总绳长 [m]，3 元；None = 无前馈
        gain: 0~1 前馈系数（0 = 关闭；模型可信才给 1）

    Returns:
        [电机 counts]×3；任一输入非法返回 `[0.0, 0.0, 0.0]`（调用方按"无前馈"
        处理，绝不因为前馈算不出来就停环 —— 它只是加速项）。
    """
    if length_ref_m is None or gain <= 0.0:
        return [0.0, 0.0, 0.0]
    out = []
    for i in range(3):
        try:
            k_i = float(k_list[i])
            dl = float(length_m[i]) - float(length_ref_m[i])
        except (TypeError, ValueError, IndexError):
            return [0.0, 0.0, 0.0]
        v = gain * k_i * dl
        if not math.isfinite(v):
            return [0.0, 0.0, 0.0]
        out.append(v)
    return out


def parse_per_cable(text, default, lo: float = 0.0, hi: float = 1e9,
                    name: str = "参数"):
    """把「1 个数」或「3 个数（逗号分隔）」解析成**逐缆**列表（2026-11-24）。

    为什么需要：三根缆的摩擦/绳长/预紧不同，一套 `kp/ki` 不可能同时最优
    （现场：C2 一直上不去、C1 却在摆）。这里给"可填 1 个或 3 个"的轻量方案，
    不改界面布局：

        "15"        → [15, 15, 15]     （一缆通吃，保持旧行为）
        "15,15,8"   → [15, 15, 8]      （C1/C2 用 15，C3 用 8）

    非法（个数不是 1/3、非数字、超界）→ 返回 `None`，调用方据此拒绝启动
    （宁可不跑，也不要拿错参数去驱动电机）。

    Args:
        text: 输入框文本；`None`/空串 → 用 `default`
        default: 缺省值（标量或 3 元组）
        lo/hi: 每项允许范围（含端点）
        name: 出错信息里用的参数名

    Returns:
        list[3] | None
    """
    raw = "" if text is None else str(text).strip()
    if not raw:
        if isinstance(default, (int, float)):
            base = [float(default)] * 3
        else:
            try:
                base = [float(v) for v in default]
            except (TypeError, ValueError):
                return None
            if len(base) != 3:
                return None
        return base if all(_finite(v) and lo <= v <= hi for v in base) else None
    parts = [p.strip() for p in raw.replace("，", ",").replace(";", ",").split(",")]
    parts = [p for p in parts if p != ""]
    try:
        vals = [float(p) for p in parts]
    except (TypeError, ValueError):
        return None
    if len(vals) == 1:
        vals = vals * 3
    if len(vals) != 3:
        return None
    if not all(_finite(v) and lo <= v <= hi for v in vals):
        return None
    return vals


def _per_cable(per, scalar, i: int, lo: float = 0.0):
    """逐缆取值：给了 `per`（3 元组）就用它，否则退回标量。内部小工具。"""
    if per is None:
        return scalar
    try:
        return float(per[i])
    except (TypeError, IndexError, ValueError):
        return scalar


def sine_target_step(base, amp: float, hz: float, phase_rad: float,
                     t: float, signs, lo: float, hi: float) -> list:
    """**正弦跟随测试**的目标生成（2026-11-24 用户要求，测张力内环动态响应）。

        f_target_i = clamp(base_i + sign_i · A · sin(2π f t + φ), lo, hi)

    设计要点：
    · `t` 由调用方从"勾上测试那一刻"起算 → `sin(0+φ)`，`φ=0` 时起点严格等于基值，
      **不会有阶跃**（阶跃会把内环的非线性/饱和混进辨识结果里）。
    · 结果夹在 `[lo, hi]`：幅度填太大会**削顶**而不是撞界停环（过载闸门要留给真故障）。
    · `base` 允许 3 元组；`signs` 同一长度，元素取符号（±1）。

    Args:
        base: 基值 [N]（长度 n）
        amp: 幅度 [N]（≥0）
        hz: 频率 [Hz]
        phase_rad: 初相 [rad]
        t: 从测试开始算起的时间 [s]
        signs: 每缆符号（±1），如 `(1,-1,-1)` 为差动
        lo/hi: 夹紧区间 [N]（`lo>hi` 时退化为 `lo`）

    Returns:
        list[float]，长度同 `base`；非法输入返回 `[]`。
    """
    if not all(_finite(v) for v in (amp, hz, phase_rad, t, lo, hi)):
        return []
    try:
        n = len(base)
        sg = [float(v) for v in signs]
    except (TypeError, ValueError):
        return []
    if n == 0 or len(sg) != n:
        return []
    s = math.sin(2.0 * math.pi * max(0.0, hz) * t + phase_rad)
    a = abs(amp)
    out = []
    for i in range(n):
        if not _finite(base[i]):
            return []
        v = float(base[i]) + (1.0 if sg[i] >= 0 else -1.0) * a * s
        v = max(lo, min(max(lo, hi), v))
        out.append(v)
    return out


def tau_trim_step(e_tau: float, integ: float, ki: float, dt: float,
                  cap: float, deadband: float = 0.005,
                  leak: float = 0.1, freeze: bool = False) -> tuple:
    """**力矩修正（漏积分外环）**一步（2026-11-24 新增）。

    为什么需要：力控的 τ 是**纯前馈**（`τ* → f_d → 追 f`），没有"τ 误差 → 修正"
    的环节。一旦内环到不了 `f_d`（积分权限不足、`max_trim` 打满、摩擦迟滞），
    实测力矩会长期低于 `τ*`，而没有任何东西去补。

    为什么**只能积分、且要漏 + 死区 + 冻结**：
        `τ_meas = R·f` 与 `τ*` 只差一个"f 追上 f_d 没有"，所以 τ 误差的响应
        **就是内环的响应**（本机内环极点 0.70，10~30 ms）。外环若带 P
        （旧实现 `Kp_τ=20`），等于给同一个快通道再套一环 → 2026-11-18 就是
        这样振的（`Kp=20,Ki=10` → 51% 的拍 α<1、摆动 0.075 N·m）。
        · `leak`：漏积分。误差消失后修正量会自己衰减（时间常数 1/leak），
          不会留一个永久偏置把张力长期顶高。
        · `deadband`：`|e|` 小于它就不积分（测量噪声不该被积）。
        · `freeze`：调用方在"能力受限（α<1）"时置 True —— 那时差距是物理上限，
          再积分只会把目标推到更不可行。

    局限（必须知道）：`τ_meas` 是**用模型 R 算出来的**，传感器在电机侧。
    若"传感器侧张力"到 `f_d` 了、而"关节侧张力"因导管摩擦差一截，
    这个外环**看不见**那部分误差。

    Args:
        e_tau: `τ* − τ_meas` [N·m]
        integ: 当前积分值 [N·m]（就是"加在 τ* 上的修正量"）
        ki: 积分增益 [1/s]；`0` = 关闭
        dt: 拍周期 [s]
        cap: 修正量上限 [N·m]（正负对称；`0` = 不限）
        deadband: 误差死区 [N·m]
        leak: 漏积分速率 [1/s]
        freeze: True = 本拍不积分（只保留/衰减）

    Returns:
        (new_integ, trim)
    """
    if not (_finite(e_tau) and _finite(integ) and _finite(ki)
            and _finite(dt) and _finite(cap)) or dt <= 0.0:
        return integ, integ
    if ki <= 0.0:
        return 0.0, 0.0
    v = integ
    if leak > 0.0:
        v *= max(0.0, 1.0 - leak * dt)       # **总是漏**：偏置不会永久留在命令里
    if not freeze and abs(e_tau) > max(0.0, deadband):
        v += ki * e_tau * dt                 # 死区外才积分（噪声不积）
    if cap > 0.0:
        v = max(-cap, min(cap, v))
    return v, v


# ============================================================
# 关节空间解耦力矩律（论文式，唯一版本）
# ============================================================

class WristForceV2Params:
    """v2 参数：**τ 目标（开环）** + TDA 分配 + 逐缆张力 PI。

    ⚠ 2026-11-24 澄清：`kp/ki` 是**历史字段**（曾经的"力矩 PI 外环"），
    现在 law 里**不再读取**它们（力矩没有闭环）。真正在用的闭环增益是
    `kp_inner/ki_inner`（张力误差 → counts/帧）。

    trim_sign 无默认值：+1 = counts 增 ⇒ 该缆张力增；−1 = 反向。
    错符号 = 正反馈飞车，必须由台架点动判向后显式给定。
    """

    __slots__ = ("tau_d", "preload_n", "kp", "ki",
                 "kp_inner", "ki_inner", "trim_sign",
                 "max_trim", "max_step", "f_max", "f_min", "deadband",
                 "r_m", "null_dir", "i_term_lim",
                 "kp3", "ki3", "max_step3", "i_term_lim3", "kd", "kd3",
                 "reverse_reset_n", "ff_length", "ff_length_ref", "k_ff", "ff_gain")

    def __init__(self, tau_d, preload_n: float,
                 kp: float, ki: float, trim_sign,
                 max_trim: float, f_max: float, f_min: float,
                 deadband: float, r_m, null_dir, max_step: float = 5.0,
                 kp_inner: float = None, ki_inner: float = None,
                 i_term_lim: float = None, *, kp3=None, ki3=None,
                 max_step3=None, i_term_lim3=None, kd: float = 0.0, kd3=None,
                 reverse_reset_n: float = 0.0,
                 ff_length=None, ff_length_ref=None, k_ff=None, ff_gain=1.0):
        if (not isinstance(tau_d, (list, tuple)) or len(tau_d) != 2
                or not all(_finite(v) for v in tau_d)):
            raise ValueError("tau_d 需为长度 2 的有限数组 [N·m]")
        # 内环增益：P/I 分离（2026-11-17）。旧的 `trim_gain`（P=I 单旋钮，
        # S·50=2.32 越界）已于 2026-11-19 删除，现在必须显式给 kp_inner/ki_inner。
        if kp_inner is None or ki_inner is None:
            raise ValueError("内环增益：kp_inner/ki_inner 必须同时给出")
        for name, v in (("kp_inner", kp_inner), ("ki_inner", ki_inner)):
            if not _finite(v) or v < 0.0:
                raise ValueError(f"{name} 需为非负有限数")
        # 未显式给 i_term_lim → 用全局钳制常量；常量关闭时退回 max_trim（旧行为）
        if i_term_lim is None:
            i_term_lim = tension_i_term_lim_counts() or float(max_trim)
        # 公共字段（trim_sign/max_trim/max_step/f_max/deadband/i_term_lim/kp/ki）
        (kp, ki, trim_sign, max_trim, max_step, f_max, deadband,
         i_term_lim) = _check_common(kp, ki, trim_sign, max_trim, max_step,
                                     f_max, deadband, i_term_lim)
        if not _finite(f_min) or f_min < 0.0:
            raise ValueError("f_min 需为非负有限数")
        if not _finite(preload_n) or preload_n < 0.0:
            raise ValueError("preload_n 需为非负有限数")
        if f_min >= f_max:
            raise ValueError("需 f_min < f_max")
        self.tau_d = [float(v) for v in tau_d]
        self.preload_n = float(preload_n)
        self.kp, self.ki = kp, ki
        self.kp_inner, self.ki_inner = float(kp_inner), float(ki_inner)
        self.trim_sign = trim_sign
        self.max_trim, self.max_step = max_trim, max_step
        self.f_max, self.f_min = f_max, float(f_min)
        self.deadband = deadband
        self.r_m = r_m       # 2×3 list，不拷贝（调用方保证一致性）
        self.null_dir = null_dir  # 3 tuple | None
        # 积分钳制（2026-11-20 补齐）：原来这里传的是 max_trim（＝不限），
        # 三个模式里只有力矩模式漏接，导致它的积分仍会无限累积。
        # 2026-11-20 二次修：上一版把 `None` 传给 `_check_common`，返回值把
        # 调用方给的 5.0 覆盖成 max_trim(5000)，等于钳制又没生效；现在
        # `_check_common` 直接吃解析好的 i_term_lim，这里只做赋值。
        self.i_term_lim = float(i_term_lim)
        # 误差微分 D 的增益 kd [s]（不是"速度阻尼"，那套已删）：0 = 纯 PI。
        if not _finite(kd) or kd < 0.0:
            raise ValueError("kd 需为非负有限数 [s]")
        self.kd = float(kd) if _finite(kd) and kd >= 0.0 else 0.0
        # 逐缆覆盖（2026-11-24）：与张力模式同一套"可填 1 个或 3 个"。
        for nm, v in (("kp3", kp3), ("ki3", ki3),
                      ("max_step3", max_step3), ("i_term_lim3", i_term_lim3),
                      ("kd3", kd3)):
            if v is None:
                setattr(self, nm, None)
                continue
            if (not isinstance(v, (list, tuple)) or len(v) != 3
                    or not all(_finite(x) and x >= 0.0 for x in v)):
                raise ValueError(f"{nm} 需为长度 3 的非负有限数组")
            setattr(self, nm, [float(x) for x in v])
        # 换向清积分门槛 [N]，0 = 关闭（2026-12-09）
        self.reverse_reset_n = _check_reverse_reset(reverse_reset_n)
        # **绳长前馈**（2026-12-13）：位姿变化 → 绳长变化 → counts，直接加到步长上。
        # `ff_length` 是本拍三缆总绳长 [m]，`ff_length_ref` 是上次补偿的参考绳长。
        # 任一为 None ⟹ 前馈关闭（行为与旧版逐位一致）。
        self.ff_length = ff_length
        self.ff_length_ref = ff_length_ref
        # 收放系数 [counts/m]，带符号（`calib.k_counts_per_m`）。前馈必须用它，
        # 不能用 trim_sign（那个只有 ±1，是方向不是幅值）。
        self.k_ff = k_ff
        # 前馈系数 0~1（0 = 关闭；1 = 按模型全额补偿）。模型可信才给 1。
        self.ff_gain = float(ff_gain) if _finite(ff_gain) else 0.0


class IncrPiState:
    """增量式 PI 状态：3 缆误差积分 + 步长小数残差（三个力控模式共用）。

    2026-11-19 合并：原先 `WristTensionState` / `WristForceV2State` 是两份
    结构相同的类（字段名一个叫 integ、一个叫 integ_f），现已统一为一份；
    旧名保留为别名，现有调用点/测试不需要改。
    """
    __slots__ = ("integ", "resid", "e_prev", "d_filt", "e_side",
                 "p_counts", "i_counts", "d_counts", "ff_counts", "tgt_prev",
                 "saturated", "integ_before")

    def __init__(self) -> None:
        self.integ = [0.0, 0.0, 0.0]
        self.resid = [0.0, 0.0, 0.0]
        # **误差微分 D**（2026-11-25 用户要求）：上一拍误差 + 一阶低通后的 ė
        self.e_prev = [0.0, 0.0, 0.0]
        self.d_filt = [0.0, 0.0, 0.0]
        # **换向判据的记忆**：上次明确在哪一侧（+1/-1/0=未定），2026-12-10
        self.e_side = [0, 0, 0]
        # **本拍输出分解**（2026-12-10，UI 曲线用）：P 项 / I 项 / D 项各多少 counts。
        # 只做观测，不参与控制；每拍由 `wrist_tension_cable_step` 覆写。
        self.p_counts = [0.0, 0.0, 0.0]
        self.i_counts = [0.0, 0.0, 0.0]
        self.d_counts = [0.0, 0.0, 0.0]
        # **速度前馈**（2026-12-10）：本拍前馈贡献 + 上一拍目标（算 Δf*）
        self.ff_counts = [0.0, 0.0, 0.0]
        self.tgt_prev = None
        self.saturated = [False] * 3
        self.integ_before = [0.0] * 3

    def apply_travel_limit(self, cable, excess_counts, trim_sign):
        """在电机坐标判断行程限幅是否禁止本次积分增长。"""
        if excess_counts:
            self.saturated[cable] = True
            if (self.integ[cable] - self.integ_before[cable]) * trim_sign * excess_counts > 0:
                self.integ[cable] = self.integ_before[cable]
            self.resid[cable] = 0.0


    def reset(self) -> None:
        self.__init__()


# 兼容别名（scope 与测试按这些名字导入）
WristTensionState = IncrPiState
WristForceV2State = IncrPiState


def wrist_force_v2_step(p: WristForceV2Params,
                         state: WristForceV2State,
                         f_n, age_ms: float, dt: float,
                         tda_solver, *, use_length_ff=True) -> tuple:
    """**力矩模式**一拍：TDA 分配 → 逐缆张力 PI → 位置增量。

    流程（与 `wrist_tda.allocation_step` 配合）：

        1) 样本前置：过期→FORCE_STALE 冻结；f>f_max→FORCE_OVERLOAD 停；
                      f<F_SENSOR_MIN_N→FORCE_SENSOR_FAULT 停；小负值钳 0 继续控
        2) τ_meas = R·f —— **只用于状态显示**，不参与控制（没有力矩外环）
        3) f_d = tda_solver(τ_d) —— 唯一分配入口，自带 α 缩放与 t 反解
        4) 每缆：换向清积分 → 误差微分 D → `_incr_step` → 乘 trim_sign

    Args:
        tda_solver: callable(r_m, null_dir, tau_r, tau_p, t_floor, fmin, fmax)
                    → (f_d[3]|None, flags, alpha)。
                    生产中传的是 `mmhand_scope._cl_tick_force` 里那个 `_solve`，
                    它把 roll 力矩换到模型系、给 f_max 留超调余量后调
                    `wrist_tda.allocation_step`（**不是**本模块的 `tda_solve`，
                    那个是"固定预紧、超界就缩 α"的旧口径，见 wrist_tda 文件头）。

    Returns:
        (trim[3] | None, flags, alpha)
        · `trim`：本拍位置增量 [counts]，**已乘 trim_sign**；None = 本拍不发命令
        · `alpha`：TDA 的力矩实现比例（1=全额；<1=目标不可达被打折）；
          错误路径为 NaN（曲线断口语义）
        · 恒等式：内环把 f 追到 f_d 后自动有 `R·f = α·τ*`（由 `R·P⁻¹=[I₂ 0]`）
    """
    f_n, flags = _sample_prelude(f_n, age_ms, dt, p.f_max)
    if f_n is None:
        return None, flags, math.nan

    # 1) 观测 τ = R·f —— **只用于状态显示**（没有力矩外环，它不参与控制）
    tau_meas_r = sum(p.r_m[0][i] * f_n[i] for i in range(3))
    tau_meas_p = sum(p.r_m[1][i] * f_n[i] for i in range(3))

    # 2) 【已移除】力矩 PI 外环。
    #    旧实现：u = sat(Kp_τ·(τ_d − R·f) + ∫, ±lim)，再把 τ_d+u 送 TDA。
    #    2026-11-18 实测（τ_d=0.1、预紧15）：外环关掉反而更好
    #        Kp=0,Ki=0  → 稳态 0.1012，摆动 0.0038，α≡1
    #        Kp=20,Ki=10 → 稳态 0.1147，摆动 0.0751，51% 的拍 α<1
    #    原因：TDA 算 f_d 精确、内环跟得上 → R·f 自然≈τ_d，外环只是在
    #    "内环还没跟上"的窗口里过度纠正 → 振荡。故 P 外环删除。
    #    ⚠ 2026-11-24 加回的是**只积分**的力矩修正（`tau_trim_step`），而且
    #    它**不在本函数里**：调用方先把 τ*+I 算好，再作为 tau_d 传进来。
    #    所以这里的 p.tau_d **可能已经含修正量**。
    #    参数 kp/ki/deadband 保留（兼容旧调用/界面布局），但本函数**不读**。

    # 3) TDA 分配（前馈：τ_d 直接进 TDA → 三缆目标张力 f_d）
    f_d, tda_flags, alpha = tda_solver(p.r_m, p.null_dir,
                                        p.tau_d[0], p.tau_d[1],
                                        p.preload_n, p.f_min, p.f_max)
    if f_d is None:
        return None, tda_flags | FORCE_TDA_INFEASIBLE, math.nan

    # 4) 张力误差 → 增量步长（内环执行，与张力/张紧模式同一增量基元）。
    #    trim_sign 在出口统一翻方向；内环 P/I 分离（2026-11-17，旧 trim_gain
    #    是 P=I 单旋钮 → S·50=2.32 越界，实测 50Hz 极限环 + 稳态跟不到目标）。
    #    2026-12-13：加**绳长前馈** —— 腕转动导致的绳长变化提前补掉，
    #    PI 只处理剩余误差（否则要等张力真的变了才动，慢一拍）。
    ff = [0.0, 0.0, 0.0]
    if use_length_ff and p.ff_length is not None and p.ff_length_ref is not None:
        # k 与 trim_sign 满足 sign(trim_sign) = −sign(k)，但**幅值不同**：
        # k 是 counts/m，trim_sign 只有 ±1。这里必须用 k（由调用方放进 p.k_ff）。
        ff = length_ff_counts(p.k_ff, p.ff_length, p.ff_length_ref, gain=p.ff_gain)
    trim = [0.0, 0.0, 0.0]
    for i in range(3):
        f_err = f_d[i] - f_n[i]
        ms_i = _per_cable(p.max_step3, p.max_step, i)
        step = wrist_tension_cable_step(
            state, i, f_err, kp=_per_cable(p.kp3, p.kp_inner, i),
            ki=_per_cable(p.ki3, p.ki_inner, i), kd=_per_cable(p.kd3, p.kd, i),
            dt=dt, max_step=ms_i, deadband=0.0,
            i_term_lim=_per_cable(p.i_term_lim3, p.i_term_lim, i),
            reverse_reset_n=p.reverse_reset_n)
        # 前馈在**电机 counts 域**叠加（`k·ΔL` 本身就是电机增量，与 trim_sign 无关）。
        # 它**不进 `_incr_step`**：那里 `step` 会被 max_step 夹、还要乘 trim_sign，
        # 而绳长补偿是"必须走到"的几何量，不该被张力环的限幅截断 ——
        # 截断它等于让绳长对不上，力控永远补不回来。限幅由调用方的
        # `max_trim`（相对起点的累计行程）兜底。
        state.ff_counts[i] = ff[i]
        trim[i] = p.trim_sign[i] * step + ff[i]
    return trim, FORCE_OK, alpha


# ============================================================
# 模式二：张力控制（每缆独立张力闭环；增量式 PI，无前馈）
# ============================================================

class WristTensionParams:
    """张力模式参数类：每缆张力目标 + 对角增量式 PI（无前馈） + 逐缆方向符号。

    trim_sign 语义同 v2：+1 = counts 增 ⇒ 该缆张力增；错填 = 正反馈飞车。
    max_step 是每拍最大位置增量 [counts]（相对增量输出，限制速度）。
    max_trim 是相对进入点允许的最大累计行程 [counts]（调用方做绝对夹紧）。
    i_term_lim 是积分**输出**的钳制 [counts]（不是状态上限；状态上限自动 = 本值/ki）。
    缺省取 `tension_i_term_lim_counts()`，为 0 时退回 max_trim；生产中由界面
    「积分上限」显式给值（默认 20）。

    **逐缆增益（2026-11-24 用户要求）**：`kp3/ki3/max_step3/i_term_lim3` 为
    长度 3 的列表，给了就**按缆覆盖**对应标量（`None` = 三缆共用标量）。
    三根缆的摩擦/绳长/预紧不同，一套增益不可能同时最优
    （现场：C2 一直上不去、C1 却在摆）。
    """

    __slots__ = ("f_target", "kp", "ki", "trim_sign",
                 "max_trim", "max_step", "f_max", "deadband", "i_term_lim",
                 "kp3", "ki3", "max_step3", "i_term_lim3", "kd", "kd3",
                 "reverse_reset_n", "kp_neg", "ki_neg", "kp3_neg", "ki3_neg",
                 "ff_gain")

    def __init__(self, f_target, kp: float, ki: float, trim_sign,
                 max_trim: float, f_max: float, deadband: float,
                 max_step: float = 5.0, i_term_lim: float = None, *,
                 kp3=None, ki3=None, max_step3=None, i_term_lim3=None,
                 kd: float = 0.0, kd3=None, reverse_reset_n: float = 0.0,
                 kp_neg: float = None, ki_neg: float = None,
                 kp3_neg=None, ki3_neg=None, ff_gain: float = 0.0):
        if (not isinstance(f_target, (list, tuple)) or len(f_target) != 3
                or not all(_finite(v) and v >= 0.0 for v in f_target)):
            raise ValueError("f_target 需为长度 3 的非负有限数组 [N]")
        # 2026-11-20：未显式给 i_term_lim → 用模块常量（与力矩模式同一个缺省口径）
        if i_term_lim is None:
            i_term_lim = tension_i_term_lim_counts() or float(max_trim)
        (kp, ki, trim_sign, max_trim, max_step, f_max, deadband,
         i_term_lim) = _check_common(kp, ki, trim_sign, max_trim, max_step,
                                     f_max, deadband, i_term_lim)
        self.f_target = [float(v) for v in f_target]
        self.kp, self.ki = kp, ki
        self.trim_sign = trim_sign
        self.max_trim, self.f_max = max_trim, f_max
        self.max_step = max_step
        self.deadband = deadband
        self.i_term_lim = i_term_lim
        # 误差微分 D 的增益 kd [s]（标准 PID 的 D，0 = 纯 PI）
        if not _finite(kd) or kd < 0.0:
            raise ValueError("kd 需为非负有限数 [s]")
        self.kd = float(kd) if _finite(kd) and kd >= 0.0 else 0.0
        # 逐缆覆盖：长度必须 3 且非负有限；给了非法值直接拒绝（不静默忽略）
        for nm, v in (("kp3", kp3), ("ki3", ki3),
                      ("max_step3", max_step3), ("i_term_lim3", i_term_lim3),
                      ("kd3", kd3)):
            if v is None:
                setattr(self, nm, None)
                continue
            if (not isinstance(v, (list, tuple)) or len(v) != 3
                    or not all(_finite(x) and x >= 0.0 for x in v)):
                raise ValueError(f"{nm} 需为长度 3 的非负有限数组")
            setattr(self, nm, [float(x) for x in v])
        # 换向清积分门槛 [N]，0 = 关闭（2026-12-09）
        self.reverse_reset_n = _check_reverse_reset(reverse_reset_n)
        # ---- 放绳方向（误差 < 0）专用增益（2026-12-10 用户要求）----
        # 收绳（e>0）用上面的 kp/ki；放绳（e<0）用这一套。None = 与收绳相同。
        # 物理依据：收绳要克服摩擦与绳张力（难），放绳靠张力自己松（易），
        # 两者用同一组增益必然一头偏硬一头偏软。
        for nm, v in (("kp3_neg", kp3_neg), ("ki3_neg", ki3_neg)):
            if v is None:
                setattr(self, nm, None)
                continue
            if (not isinstance(v, (list, tuple)) or len(v) != 3
                    or not all(_finite(x) and x >= 0.0 for x in v)):
                raise ValueError(f"{nm} 需为长度 3 的非负有限数组")
            setattr(self, nm, [float(x) for x in v])
        self.kp_neg = None if kp_neg is None else _check_pos(kp_neg, "kp_neg")
        self.ki_neg = None if ki_neg is None else _check_pos(ki_neg, "ki_neg")
        # ---- 目标速度前馈（2026-12-10 用户要求）----
        # ff_i = ff_gain × Δf*_i          [counts]，ff_gain 单位 counts/N
        # 标称：C1 ≈ 19.8、C2/C3 ≈ 21.6（= |k|/1000 ÷ 5.5 N/mm）
        # 直接填 counts/N 而不是 0~1 系数 —— S 不确定时由你手调，不依赖标称值。
        self.ff_gain = _check_pos(ff_gain, "ff_gain")


# 张力环状态类见上面的 `IncrPiState`（三个力控模式共用）。


def _check_pos(v, name: str) -> float:
    """非负有限数校验（放绳方向增益用）。"""
    if not _finite(v) or v < 0.0:
        raise ValueError(f"{name} 需为非负有限数")
    return float(v)


def _check_reverse_reset(v) -> float:
    """换向清积分门槛校验：非负有限；0 = 关闭。"""
    if not _finite(v) or v < 0.0:
        raise ValueError("reverse_reset_n 需为非负有限数 [N]")
    return float(v)


def reverse_reset_integ(side: int, e: float, margin_n: float) -> tuple:
    """带记忆的换向判据：误差明确在一侧 → 明确翻到另一侧时清积分。

    **必须带记忆**。2026-12-10 实测：不带记忆的"上一拍正、这一拍负"写法
    几乎永不触发 —— 误差跨零要经过死区（`|e|≤0.05` 被置 0），所以
    "同一拍跨过整条 ±门槛带"是极罕见事件。用真实数据统计：

        门槛 0.1 N：单拍判据 1 次 / 带记忆 22 次
        门槛 0.15 N：单拍判据 0 次 / 带记忆 22 次

    Args:
        side: 上一次确认的侧别（+1 / −1 / 0=尚未确定）
        e: 本拍误差 [N]（已过死区）
        margin_n: 门槛 [N]；<=0 表示关闭

    Returns:
        (新侧别, 本拍是否清零)。侧别只在明确越过门槛时更新，中间带保持原值。
    """
    if margin_n <= 0.0:
        return 0, False
    if e > margin_n:
        new_side = 1
    elif e < -margin_n:
        new_side = -1
    else:
        new_side = side                       # 门槛内：保持记忆
    reset = new_side != side and side != 0    # 明确换边才清
    return new_side, reset


def wrist_tension_cable_step(state: WristTensionState, cable: int, error_n: float,
                            *, kp: float, ki: float, dt: float, max_step: float,
                            i_term_lim: float, deadband: float = 0.05,
                            kd: float = 0.0,
                            reverse_reset_n: float = 0.0,
                            ff_counts: float = 0.0) -> int:
    """单缆张力 PID。调用方校验反馈并将收绳为正的步长转换为电机方向。

    `kd`（2026-11-25）：**误差微分 D**（标准 PID 的 D），内部按 `+kd·dė/dt` 加上。
    `kd=0` = 纯 PI（旧行为）。

    `reverse_reset_n`（2026-12-09）：换向清积分门槛 [N]，`0` = 关闭（旧行为）。
    """
    error = 0.0 if abs(error_n) <= deadband else error_n
    if reverse_reset_n > 0.0:
        state.e_side[cable], _rst = reverse_reset_integ(
            state.e_side[cable], error, reverse_reset_n)
        if _rst:
            state.integ[cable] = 0.0
    d_e, state.d_filt[cable] = tension_d_err_counts(
        kd, error, state.e_prev[cable], dt, max_step, state.d_filt[cable])
    state.e_prev[cable] = error
    # 本拍输出分解（只供 UI 观测，不参与控制）。与 `_incr_step` 的 ①② 步同式：
    #   I = clamp(ki·clamp(∫e, ±i_term_lim/ki), ±i_term_lim)
    lim_state = (i_term_lim / ki) if ki > 0.0 else 0.0
    integ_now = max(-lim_state, min(lim_state, state.integ[cable]))
    state.p_counts[cable] = kp * error
    state.i_counts[cable] = max(-i_term_lim, min(i_term_lim, ki * integ_now))
    state.d_counts[cable] = d_e
    state.ff_counts[cable] = ff_counts
    state.integ_before[cable] = integ_now
    raw = state.p_counts[cable] + state.i_counts[cable] + d_e + ff_counts
    state.saturated[cable] = abs(raw) >= max_step
    state.integ[cable], state.resid[cable], step = _incr_step(
        error, state.integ[cable], state.resid[cable], kp, ki, dt, max_step,
        i_term_lim, d_e, ff_counts)
    return step


def wrist_tension_step(p: WristTensionParams,
                       state: WristTensionState,
                       f_n, age_ms: float, dt: float) -> tuple:
    """张力控制一拍：每缆独立 PI，**输出本拍位置增量（相对模式）**。

        e    = f_target − f_meas（|e|≤deadband → 0）
        du   = Kp·e + clamp(Ki·I, ±i_term_lim) + Kd·dė/dt + FF      # counts/拍
        du   = clamp(du, ±max_step)
        step = round(resid + du); resid -= step                     # 小数残差进位
        trim = trim_sign · step

    每拍按综合输出做条件积分，步长饱和时允许反向解饱和。

    `Kd` 是**误差微分 D**（标准 PID，2026-11-25 定案）：误差减小时 `dė/dt<0`
    → D 为负 → 自动刹车，所以 `+` 就是阻尼。旧的"速度阻尼"（用舵机回传的
    `Present Speed`）已删除。

    `Kp/Ki` 可以是**方向分段**的：`e<0`（张力偏高、要放绳）时用 `kp_neg/ki_neg`
    那一套（2026-12-10）—— 收绳要克服摩擦、放绳靠张力自松，同一组增益必然一头偏硬。

    调用方按 `out = 实测当前位置 + trim` 下发；`max_trim` 由调用方做
    "相对进入点的累计行程"夹紧。死区内 e 归零（不再走）。
    与标准增量式（Kp·Δe）不同：这里 P 直接作用在 e 上，所以 Ki=0 时
    只要 e≠0 也会每拍走一点，不会"只动一次"。
    对角结构=腱空间方案（台架起步/直观操作用）。

    Returns:
        (trim[3] | None, flags)
    """
    f_n, flags = _sample_prelude(f_n, age_ms, dt, p.f_max)
    if f_n is None:
        return None, flags
    trim = [0.0, 0.0, 0.0]
    for i in range(3):
        ms_i = _per_cable(p.max_step3, p.max_step, i)
        # 方向分段增益（2026-12-10）：看到误差符号再选档。
        # e>0 = 要收绳（张力偏低）；e<0 = 要放绳（张力偏高）。
        err_i = p.f_target[i] - f_n[i]
        if err_i < 0.0 and (p.kp3_neg is not None or p.kp_neg is not None):
            kp_i = (p.kp3_neg[i] if p.kp3_neg is not None
                    else (p.kp_neg if p.kp_neg is not None else p.kp))
            ki_i = (p.ki3_neg[i] if p.ki3_neg is not None
                    else (p.ki_neg if p.ki_neg is not None else p.ki))
        else:
            kp_i = _per_cable(p.kp3, p.kp, i)
            ki_i = _per_cable(p.ki3, p.ki, i)
        # 速度前馈：目标这一拍变了多少 N → 提前给对应 counts
        ff_i = 0.0
        if p.ff_gain > 0.0 and state.tgt_prev is not None:
            ff_i = p.ff_gain * (p.f_target[i] - state.tgt_prev[i])
        # 误差微分 D 在 `wrist_tension_cable_step` 里算（那里才有 f_err）
        step = wrist_tension_cable_step(
            state, i, err_i,
            kp=kp_i, ki=ki_i,
            dt=dt, max_step=ms_i,
            i_term_lim=_per_cable(p.i_term_lim3, p.i_term_lim, i),
            deadband=p.deadband, kd=_per_cable(p.kd3, p.kd, i),
            reverse_reset_n=p.reverse_reset_n, ff_counts=ff_i)
        trim[i] = p.trim_sign[i] * step
    state.tgt_prev = list(p.f_target)
    return trim, FORCE_OK


# ============================================================
# 模式三：张紧控制（零空间预紧单旋钮，力矩守恒）
# ============================================================

class WristTightParams:
    """张紧模式参数类：目标预紧 t（沿 +n̂ 的张力分量）+ 增量式 PI + 方向地板。

    数学：修正步长沿零空间分布 du_i ∝ e·n̂_i，由 R·n̂=0 保证 τ 守恒、
    Σdu_i·n̂_i 跟 e 保证预紧分量跟误差（整数步长四舍五入偏差 ≤0.5c/缆）。
    n̂ None → 不可用。输出本拍整数步长，调用方按 实测当前位置+步长 下发。

    f_min 方向地板（PLAN v8.2 D4 / v8.3 裁定）：f_i ≤ f_min 且 step<0 →
    本拍禁放（step<0=物理放绳，与 trim_sign 无关：Δcounts=sign×step，
    Δ张力=sign×Δcounts=sign(step)），并清 integ/resid 防积分/残差继续放。
    可证不变式（增益/路径无关）：f_i 终 ≥ min(f_i 起, f_min) − 一步粒度。
    起始低于地板的缆不会被地板抬起（那是 err>0 紧方向的事）；f_min=0 禁用。
    """

    __slots__ = ("t_target", "kp", "ki", "trim_sign",
                 "max_trim", "max_step", "f_max", "f_min", "deadband", "null_dir",
                 "i_term_lim")

    def __init__(self, t_target: float, kp: float, ki: float, trim_sign,
                 max_trim: float, f_max: float, deadband: float, null_dir,
                 max_step: float = 5.0, f_min: float = 0.0,
                 i_term_lim: float = None):
        if not _finite(t_target) or t_target < 0.0:
            raise ValueError("t_target 需为非负有限数 [N]")
        # 2026-11-20：未显式给 i_term_lim → 用模块常量（与张力/力矩同一个缺省口径）
        if i_term_lim is None:
            i_term_lim = tension_i_term_lim_counts() or float(max_trim)
        (kp, ki, trim_sign, max_trim, max_step, f_max, deadband,
         i_term_lim) = _check_common(kp, ki, trim_sign, max_trim, max_step,
                                     f_max, deadband, i_term_lim)
        if not _finite(f_min) or f_min < 0.0 or f_min >= f_max:
            raise ValueError("f_min 需为 0（禁用）或 [0, f_max)")
        if null_dir is not None and (not isinstance(null_dir, (list, tuple))
                                     or len(null_dir) != 3):
            raise ValueError("null_dir 需为长度 3 数组或 None")
        self.t_target = float(t_target)
        self.kp, self.ki = kp, ki
        self.trim_sign = trim_sign
        self.max_trim, self.max_step = max_trim, max_step
        self.f_max = f_max
        self.f_min = float(f_min)
        self.deadband = deadband
        self.null_dir = null_dir
        self.i_term_lim = i_term_lim


# ============================================================
# 张紧模式：2026-11-19 起**实现在 mmhand_scope._cl_tick_tight**
#   f_d = t*·n̂ → 复用 wrist_tension_step（每缆绝对目标）
# 旧的单标量 PI（wrist_tight_step + WristTightState + 方向地板）已删除：
#   反馈秩只有 1，n̂_i 小的缆不可观测；新结构秩 3。
# 这里只保留 `WristTightParams` 作为**参数容器**（scope 仍在用）。
# ============================================================

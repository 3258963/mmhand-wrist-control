"""界面参数校验、反馈限值与控制线程参数快照。"""

from __future__ import annotations

import math
from types import MappingProxyType

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QLineEdit

import wrist.geometry.model as geometry
from wrist.control.allocation import capacity_closed_form, preload_window
from wrist.control.coordinates import pitch_model_deg, ui_to_model_torque
from wrist.control.feedforward import LeadModel
from wrist.control.force import (
    WristForceV2Params,
    WristTensionParams,
    WristTightParams,
    parse_per_cable,
)
from wrist.control.position import MODEL_AXIS_SIGN, SERVO_LEAD_GAIN_S, WristControlParams
from wrist.feedback.limits import TensionLimits
from wrist.modes import FORCE_MODES, TORQUE_MODES
from wrist.settings import (
    FORCE_NULL_MIN_SHARE,
    MOTOR_SOFT_LIMIT,
    SERVO_MAX_COUNTS_PER_S,
    SERVO_TARGETS,
)


class ParametersMixin:
    @staticmethod
    def _cl_edit(tooltip: str, text: str = "0") -> QLineEdit:
        e = QLineEdit(text)
        e.setToolTip(tooltip)
        e.setInputMethodHints(Qt.ImhDigitsOnly | Qt.ImhLatinOnly)
        e.setFixedWidth(90)  # 与 _row_grid 的控件列宽一致
        e.setAlignment(Qt.AlignCenter)
        return e

    def _cl_fval(self, key: str, default: float, lo: float, hi: float):
        """读闭环参数框 → float（钳到 [lo, hi]）。

        控制线程独立后，工作线程不再碰控件 —— 它读 GUI 侧
        每 50 ms 生成的文本快照 `_cl_snap`；GUI 线程仍直接读控件（测试同路径）。
        """
        text = self._cl_text(key)
        try:
            v = float(text.strip().replace("−", "-"))
        except (ValueError, AttributeError):
            return default
        return max(lo, min(hi, v)) if math.isfinite(v) else math.nan

    def _cl_fval3_opt(self, key: str, lo: float, hi: float):
        """读逐缆参数；留空返回 None（表示"沿用另一套"）。

        与 `_cl_fval3` 的区别：那个留空会回默认值，这里留空必须能表达
        "不单独设置"，所以返回 None。格式错误仍抛 ValueError。
        """
        text = self._cl_text(key)
        if text is None or not str(text).strip():
            return None
        vals = parse_per_cable(str(text).strip(), None, lo, hi, name=key)
        if vals is None:
            raise ValueError(f"{key} 格式非法")
        return [float(v) for v in vals]

    def _cl_fval3(self, key: str, default, lo: float, hi: float):
        """读取一个共用值或三个逐缆值，并按给定范围校验。"""
        text = self._cl_text(key)
        return parse_per_cable(text, default, lo, hi, name=key)

    def _force_geometry(self, roll, pitch):
        """按真实模型角计算。位置模式目标范围不参与力封闭判断，仍执行关节硬边界。"""
        dr, dp = self.wrist_calib.zero_offset_deg if self.wrist_calib else (0.0, 0.0)
        r, p = MODEL_AXIS_SIGN[0] * roll + dr, pitch_model_deg(pitch) + dp
        key = (roll, pitch, r, p)
        cached = getattr(self, "_force_geo_cache", None)
        if cached is not None and cached[0] == key:
            return cached[1], None
        if not all(map(math.isfinite, key)):
            return None, "位姿或标定零偏非有限值"
        pose = f"Roll={roll:+.4f}° Pitch={pitch:+.4f}°，模型角 {r:+.4f}°/{p:+.4f}°"
        if abs(roll) > 60.0 or not -40.0 <= pitch <= 60.0:
            return None, f"关节行程越界（Roll ±60°，Pitch −40°…60°），{pose}"
        rr, pr = math.radians(r), math.radians(p)
        out = geometry.wrist_eval(rr, pr)
        if not out.math_valid:
            return None, f"几何模型无效，{pose}"
        null = geometry.positive_null_direction(rr, pr, out_model=out)
        if null is None:
            return None, f"力封闭失败，无全正预紧方向，{pose}"
        nmin = min(null)
        if nmin < FORCE_NULL_MIN_SHARE:
            return None, (
                f"力封闭病态，C{null.index(nmin) + 1} 预紧份额 "
                f"{nmin:.4f} < {FORCE_NULL_MIN_SHARE:g}，{pose}"
            )
        pair = (out, null)
        self._force_geo_cache = key, pair
        return pair, None

    def _force_geo(self, roll, pitch):
        return self._force_geometry(roll, pitch)[0]

    def _wrist_length_now(self):
        """当前实测位姿的三缆总绳长 [m]，给绳长前馈用。

        `geometry.wrist_eval` 把总长记在 `s_m[ROLL]`、`s_m[PITCH]` 恒为 0（V4 约定），
        所以两行相加才是总长 —— 只读 `s_m[PITCH]` 会静默拿到 0。

        取不到位姿 / 模型无效 → None（调用方据此关闭前馈，不停环：
        前馈只是加速项，缺了它力控仍按 PI 正常跑）。
        """
        pose = self._wrist_pose_now()
        if pose is None:
            return None
        geo = self._force_geo(*pose)
        if geo is None:
            return None
        out = geo[0]
        if not out.math_valid:
            return None
        return [out.s_m[0][i] + out.s_m[1][i] for i in range(3)]

    def _tension_limits(self):
        """GUI 解析一次，控制线程每拍使用不可变快照，张力线程另读最新发布值。"""
        if not self._in_gui_thread():
            return self._snapshot().get("__limits", self._published_limits)
        guard = self._tension_guard_saved["f_min"].strip()
        stop = self.cl_edits["fmax_f"].text().strip()
        try:
            if self._cl_mode == "c1_position":
                edits = self._c1_position_edits
                return TensionLimits.parse(
                    edits["c1_pos_min_n"].text(),
                    edits["c1_pos_work_n"].text(),
                    edits["c1_pos_max_n"].text(),
                    global_stop=stop,
                    guard_min=guard,
                )
            return TensionLimits.parse(
                self.cl_edits["f_min"].text().strip(),
                self.cl_edits["f_work"].text(),
                stop,
                guard_min=guard,
            )
        except ValueError:
            return None

    def _publish_limits(self):
        limits = self._tension_limits()
        if limits is not None:
            self._published_limits = limits
        hybrid = self._cl_mode == "c1_position"
        work = self._c1_position_edits["c1_pos_work_n"] if hybrid else self.cl_edits["f_work"]
        work.setPlaceholderText(f"自动 {limits.working:g}" if limits else "检查上限")
        if hybrid:
            self._hybrid_limit_note.setText(
                f"三缆生效值  张力上限 {limits.working:g} N   直停上限 {limits.stop:g} N"
                if limits
                else "请检查张力上下限和通用直停值"
            )
        if self.tension_fmax_edit is not None:
            self.tension_fmax_edit.setText(f"{limits.stop:g}" if limits else "非法")

    def _effective_flimits(self):
        """分配、目标、可行性和启动检查只用工作范围。"""
        limits = self._tension_limits()
        return (limits.minimum, limits.working, True) if limits else (0.0, 0.0, False)

    def _force_fmax(self):
        """控制律中的样本保护值，不能拿工作上限判断实测过载。"""
        limits = self._tension_limits()
        return limits.stop if limits else 0.0

    def _t_bound_note(self) -> str:
        """张紧 t 越界预警（t_min/t_max 留空=0 不启用；只提示不停环——
        硬安全由逐缆 fmax 过载停环负责）。n̂ 缺失/无数据时返回空。"""
        t_min = self._cl_fval("t_min", 0.0, 0.0, 200.0)
        t_max = self._cl_fval("t_max", 0.0, 0.0, 200.0)
        if t_min <= 0.0 and t_max <= 0.0:
            return ""
        last = self._tension_last
        pose = self._wrist_pose_now()
        if last is None or pose is None:
            return ""
        geo = self._force_geo(pose[0], pose[1])
        if geo is None or geo[1] is None:
            return ""
        t = sum(last[1][i] * geo[1][i] for i in range(3))
        if t_max > 0.0 and t > t_max:
            return f"⚠预紧超限 t={t:.1f}>{t_max:g}N"
        if t_min > 0.0 and t < t_min:
            return f"⚠预紧丢失 t={t:.2f}<{t_min:g}N"
        return ""

    def _cl_text(self, key: str, default: str = "") -> str:
        """读参数框文本（跨线程安全）：工作线程读 GUI 快照，GUI 线程读控件。"""
        if not self._in_gui_thread():
            return self._snapshot().get(key, default)
        w = self.cl_edits.get(key)
        return w.text() if w is not None else default

    def _force_trim_sign(self):
        """收绳方向与标定的放绳方向相反，不使用手动点动方向。"""
        calib = self.wrist_calib
        if calib is None:
            return None
        k = calib.k_counts_per_m
        if len(k) != 3 or any(not math.isfinite(v) or v == 0.0 for v in k):
            return None
        return [-1 if v > 0.0 else 1 for v in k]

    def _capacity_note(self, r_m, nd, t_floor, f_min, f_max) -> str:
        """显示当前姿态、张力范围和预紧约束允许的力矩能力。"""
        caps = []
        for d in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
            m = capacity_closed_form(r_m, nd, *ui_to_model_torque(*d), t_floor, f_min, f_max)
            caps.append(m if m is not None and math.isfinite(m) else 0.0)
        return f"cap(r±{caps[0]:.2f}/{caps[1]:.2f} p±{caps[2]:.2f}/{caps[3]:.2f})N·m"

    def _torque_axes(self):
        return (
            self._cl_flag("__roll_on", self.cl_roll_check),
            self._cl_flag("__pitch_on", self.cl_pitch_check),
        )

    def _force_ff_gain(self):
        return self._cl_fval("ff_len", 0.0, 0.0, 1.0)

    def _lock_lead_settings(self, locked):
        self._lead_row.setVisible(self._cl_mode in TORQUE_MODES)
        self.cl_lead_check.setEnabled(not locked)
        self._lead_fields.setEnabled(not locked)
        self.cl_edits["ff_len"].setEnabled(not locked)

    @staticmethod
    def _parse_lead_model(values):
        if not values.get("__lead") or not float(values.get("ff_len", "").strip() or 0):
            return None
        model = LeadModel(
            float(values["ff_response"]),
            float(values["ff_speed"]),
            float(values["ff_reserve"]) / 100,
        )
        if (
            model.speed_cps > SERVO_MAX_COUNTS_PER_S
            or model.gain_s < 0.01
            or model.speed_cps / model.gain_s < 1
        ):
            raise ValueError("响应模型超界")
        return model

    def _force_params_v2(self, roll, pitch):
        """读力控 UI + 动态 R(q) → WristForceV2Params | None（力矩模式）。"""
        geo = self._force_geo(roll, pitch)
        if geo is None:
            return None
        out, nd = geo
        r_max = self._cl_fval("tau_r_max", 0.0, 0.0, 100.0)
        p_max = self._cl_fval("tau_p_max", 0.0, 0.0, 100.0)
        imp = getattr(self, "_imp_tau", None)
        if self._cl_mode == "impedance" and imp is not None:
            tau_r, tau_p = imp
        else:
            tau_r = self._cl_fval("tau_roll", 0.0, -100.0, 100.0)
            tau_p = self._cl_fval("tau_pitch", 0.0, -100.0, 100.0)
        roll_on, pitch_on = self._torque_axes()
        if not roll_on:
            tau_r = 0.0
        if not pitch_on:
            tau_p = 0.0
        if r_max > 0.0:
            tau_r = max(-r_max, min(r_max, tau_r))
        if p_max > 0.0:
            tau_p = max(-p_max, min(p_max, tau_p))
        try:
            mt = self._cl_fval("max_trim", 3000.0, 1.0, 50000.0)
            return WristForceV2Params(
                tau_d=(tau_r, tau_p),
                preload_n=self._cl_fval("preload", 5.0, 0.0, 100.0),
                kp=0.0,
                ki=0.0,
                trim_sign=self._force_trim_sign(),
                kp_inner=self._cl_fval("kp_f", 15.0, 0.0, 10000.0),
                ki_inner=self._cl_fval("ki_f", 20.0, 0.0, 10000.0),
                max_trim=mt,
                f_max=self._force_fmax(),
                f_min=self._effective_flimits()[0],
                deadband=0.0,  # 兼容字段，力矩内环使用连续误差
                r_m=out.r_m,
                null_dir=nd,
                max_step=self._cl_fval("max_step_f", 20.0, 0.1, 2000.0),
                i_term_lim=self._tension_i_term_lim(mt),
                kp3=self._cl_fval3("kp_f", 15.0, 0.0, 10000.0),
                ki3=self._cl_fval3("ki_f", 20.0, 0.0, 10000.0),
                max_step3=self._cl_fval3("max_step_f", 20.0, 0.1, 2000.0),
                i_term_lim3=self._cl_fval3(
                    "i_term_lim", float(self._tension_i_term_lim(mt)), 0.0, 1e6
                ),
                reverse_reset_n=self._cl_fval("reverse_reset_n", 0.0, 0.0, 10.0),
                ff_length=tuple(a + b for a, b in zip(*out.s_m)),
                ff_length_ref=getattr(self, "_ff_len_ref", None),
                k_ff=(self.wrist_calib.k_counts_per_m if self.wrist_calib is not None else None),
                ff_gain=self._force_ff_gain(),
            )
        except (ValueError, KeyError):
            return None

    def _tension_i_term_lim(self, max_trim: float) -> float:
        """积分累积上限 [counts]，四种张力内环共用，界面上可调。

        输出贡献和状态均受该值约束，另外执行条件积分。
          · 贡献上限 = 本值（counts）
          · 状态上限 = 本值 / Ki（N·s）—— 由 `_incr_step` 自动换算
          · 填 0 = 关闭积分（`lim_state=0` ⟹ 状态恒 0 ⟹ 纯 P）
        `max_trim` 参数保留只为兼容旧调用点，不再参与回退。
        """
        return self._cl_fval("i_term_lim", 5.0, 0.0, 2000.0)

    def _tension_params(self):
        """读力控 UI → WristTensionParams | None（张力模式，每缆独立）。

        `kp_f / ki_f / i_term_lim / max_step_f` 支持逐缆填写
        （"15" 或 "15,15,8"，逗号分隔按 C1,C2,C3）。三根缆的摩擦/绳长不同，
        一套增益不可能同时最优；填错格式直接返回 None（拒绝开环）。
        """
        try:
            mt = self._cl_fval("max_trim", 3000.0, 1.0, 50000.0)
            kp3 = self._cl_fval3("kp_f", 15.0, 0.0, 10000.0)
            ki3 = self._cl_fval3("ki_f", 20.0, 0.0, 10000.0)
            ms3 = self._cl_fval3("max_step_f", 20.0, 0.1, 2000.0)
            itl3 = self._cl_fval3("i_term_lim", float(self._tension_i_term_lim(mt)), 0.0, 1e6)
            if kp3 is None or ki3 is None or ms3 is None or itl3 is None:
                return None
            return WristTensionParams(
                f_target=tuple(
                    min(self._effective_flimits()[1], self._cl_fval(f"f{i}_tgt", 2.0, 0.0, 50.0))
                    for i in (1, 2, 3)
                ),
                kp=kp3[0],
                ki=ki3[0],
                max_step=ms3[0],
                i_term_lim=itl3[0],
                trim_sign=self._force_trim_sign(),
                max_trim=mt,
                f_max=self._force_fmax(),
                deadband=0.05,
                kp3=kp3,
                ki3=ki3,
                max_step3=ms3,
                i_term_lim3=itl3,
                reverse_reset_n=self._cl_fval("reverse_reset_n", 0.0, 0.0, 10.0),
                # 放绳方向增益：留空 = None（与收绳相同）
                kp3_neg=self._cl_fval3_opt("kp_neg", 0.0, 10000.0),
                ki3_neg=self._cl_fval3_opt("ki_neg", 0.0, 10000.0),
                ff_gain=self._cl_fval("ff_gain", 0.0, 0.0, 1000.0),
            )
        except (ValueError, KeyError):
            return None

    def _tight_params(self, roll, pitch):
        """给出本拍张紧参数和拒绝原因。复查时不修改界面或控制状态。"""
        geo = self._force_geo(roll, pitch)
        if geo is None:
            return None, self._force_geometry(roll, pitch)[1] or "无法计算当前几何"
        out, nd = geo
        if nd is None or any(v <= 0.0 for v in nd):
            return None, "当前姿态无全正预紧方向"
        fmin_eff, fmax_eff, ok = self._effective_flimits()
        if not ok:
            return None, "三绳张力上下限无效"
        r_m = out.r_m if hasattr(out, "r_m") else out
        window = preload_window(r_m, nd, 0.0, 0.0, fmin_eff, fmax_eff)
        if window is None:
            return None, "当前姿态和张力范围没有可行预紧区间"
        lower, upper = window
        t_min = self._cl_fval("t_min", 0.0, 0.0, 200.0)
        t_max = self._cl_fval("t_max", 0.0, 0.0, 200.0)
        if t_min > 0.0 and t_max > 0.0 and t_max <= t_min:
            return None, "预紧上限 tmax 必须高于 tmin"
        t_tgt = self._cl_fval("preload", 5.0, 0.0, 200.0)
        if t_max > 0.0:
            t_tgt = min(t_tgt, t_max)
        if not lower <= t_tgt <= upper:
            return None, (
                f"有效目标 t={t_tgt:g} N 不在当前姿态的可行区间 "
                f"[{lower:.3f}, {upper:.3f}] N 内，请核对预紧目标和三绳张力范围"
            )
        try:
            mt = self._cl_fval("max_trim", 3000.0, 1.0, 50000.0)
            params = WristTightParams(
                t_target=t_tgt,
                kp=self._cl_fval("kp_f", 15.0, 0.0, 10000.0),
                ki=self._cl_fval("ki_f", 20.0, 0.0, 10000.0),
                trim_sign=self._force_trim_sign(),
                max_trim=mt,
                f_max=fmax_eff,
                deadband=0.05,
                null_dir=nd,
                max_step=self._cl_fval("max_step_f", 20.0, 0.1, 2000.0),
                f_min=fmin_eff,
                i_term_lim=self._tension_i_term_lim(mt),
            )
        except (ValueError, KeyError) as exc:
            return None, str(exc)
        return params, None

    def _read_cl_params(self):
        """从界面读取位置参数，供每 50 ms 更新的快照使用。"""
        prm = WristControlParams()
        prm.kp = self._cl_fval("kp", 0.2, 0.0, 5.0)
        prm.ki = self._cl_fval("ki", 0.05, 0.0, 100.0)
        prm.kd = self._cl_fval("kd", 0.05, 0.0, 10.0)
        prm.k_ff = self._cl_fval("k_ff", 0.3, 0.0, 1.0)
        prm.deadband_deg = self._cl_fval("deadband", 0.3, 0.0, 10.0)
        prm.target_limit_deg = self._cl_fval("limit", 25.0, 1.0, 90.0)
        prm.i_limit_deg = prm.target_limit_deg  # 积分项最多等效"一个满量程角"
        prm.soft_limit = MOTOR_SOFT_LIMIT
        prm.max_step = self._cl_fval("max_step_f", 20.0, 0.1, 2000.0)
        # 分轴每拍限幅（0 = 不限，仍由 max_step 兜底）
        prm.max_step_roll = self._cl_fval("max_step_r", 0.0, 0.0, 2000.0)
        prm.max_step_pitch = self._cl_fval("max_step_p", 0.0, 0.0, 2000.0)
        for i, m in enumerate(SERVO_TARGETS):
            origin = self._motor_origin.get(m)
            if origin is None:
                return None
            prm.origin[i] = origin
            kr, kp = self._cl_gain_vals.get(m, (0.0, 0.0))
            prm.gain_roll[i] = kr if self.cl_roll_check.isChecked() else 0.0
            prm.gain_pitch[i] = kp if self.cl_pitch_check.isChecked() else 0.0
        return prm

    def _check_cmd_authority(self) -> None:
        """按历史 M27 的速度/误差比估计饱和风险，仅提示，不改变任何增益或限幅。"""
        if self._cl_mode == "c1_position":
            params = self._c1_position_params
            if params is None:
                return
            lead = max(params.c1.max_step, params.angles.max_step)
        else:
            limits = self._cl_fval3("max_step_f", 20.0, 0.1, 2000.0)
            if not limits:
                return
            lead = max(limits)
        speed = lead * SERVO_LEAD_GAIN_S
        if speed > SERVO_MAX_COUNTS_PER_S:
            self._ctrl_status(
                f"⚠ 领先量 {lead:g} counts 按 M27 历史数据估算约 {speed:.0f} c/s，"
                f"超过固件限速 {SERVO_MAX_COUNTS_PER_S:.0f} c/s，存在速度饱和风险",
                log=False,
            )
            self._safety(
                "CL_CMD_OVERCAP", cap_cps=round(speed, 1), max_step=lead, gain_s=SERVO_LEAD_GAIN_S
            )

    def _lead_values(self):
        values = {k: w.text() for k, w in self.cl_edits.items()}
        values["__lead"] = self.cl_lead_check.isChecked()
        return values

    def _refresh_cl_param_cache(self) -> None:
        """GUI 线程每 50 ms 刷新一次闭环参数快照（工作线程只读快照）。

        为什么：Qt 规定控件只能在 GUI 线程访问；控制线程现在独立运行，
        若在控制线程里读 `QLineEdit.text()` / `isChecked()` 属于未定义行为。
        顺带把「字符串→float」的解析从 100 Hz 降到 20 Hz。
        """
        if not self._in_gui_thread():
            return
        snap = self._lead_values()
        snap["__error"] = self._parameter_error(snap)
        snap["__limits"] = self._tension_limits()
        if snap["__limits"] is not None:
            self._published_limits = snap["__limits"]
        for key, widget in (
            ("__roll_on", self.cl_roll_check),
            ("__pitch_on", self.cl_pitch_check),
            ("__ff_on", self.cl_ff_check),
            ("__record_on", self.cl_record_check),
            ("__auto", self.cl_auto_tune_check),
            ("__sine", self.cl_tension_sine_check),
            ("__mix_auto", self.cl_c1_auto_check),
            ("__mix_sine", self.cl_c1_sine_check),
        ):
            snap[key] = widget.isChecked()
        snap["__c1"] = MappingProxyType({k: w.text() for k, w in self._c1_position_edits.items()})
        snap["__guards"] = MappingProxyType(dict(self._tension_guard_saved))
        self._cl_param_cache = self._c1_position_params = None
        if self.cl_enabled and not snap["__error"]:
            if self._cl_mode == "c1_position":
                self._c1_position_params = self._read_c1_position_params()
            else:
                self._cl_param_cache = self._read_cl_params()
        snap["__position"] = self._cl_param_cache
        snap["__hybrid"] = self._c1_position_params
        self._cl_snap = MappingProxyType(snap)
        if self._experiment is not None:
            settings = self._experiment_settings()
            if settings != self._experiment_config:
                changes = {k: v for k, v in settings.items() if self._experiment_config.get(k) != v}
                self._experiment.event("PARAM_CHANGE", changes)
                self._experiment_config = settings

    def _snapshot(self):
        return getattr(self._tick, "snap", self._cl_snap) or {}

    def _parameter_error(self, values):
        # 允许空白默认值，非空参数必须能完整解析，拒绝 NaN/Inf。
        triples = {"kp_f", "ki_f", "kp_neg", "ki_neg", "i_term_lim", "sine_sign", "max_step_f"}
        for k, text in values.items():
            if k in ("__lead", "ff_response", "ff_speed", "ff_reserve"):
                continue
            if k == "trim_sign" or not text.strip():
                continue
            if self._cl_mode == "c1_position" and k != "fmax_f":
                continue
            parts = text.replace("−", "-").replace("，", ",").replace(";", ",").split(",")
            try:
                if len(parts) not in ((1, 3) if k in triples else (1,)) or not all(
                    math.isfinite(float(x)) for x in parts
                ):
                    raise ValueError
            except ValueError:
                return f"闭环参数 {k} 非法"
        if self._cl_mode in TORQUE_MODES:
            try:
                if not 0 <= float(values.get("ff_len", "").strip() or 0) <= 1:
                    return "绳长前馈系数必须在 0 到 1 之间"
                model = self._parse_lead_model(values)
                if model is not None:
                    steps = parse_per_cable(values["max_step_f"], 20.0, 0.1, 2000.0)
                    if steps and min(steps) < 1:
                        return "协调前馈需要各缆步长上限至少为 1 count"
            except (KeyError, ValueError):
                return "协调前馈需有效的响应增益、带载速度和 PI 预留比例"
        if self._cl_mode == "position" and self._cl_fval3("max_step_f", 20.0, 0.1, 2000.0) is None:
            return "位置逐缆限幅非法"
        if self._cl_mode in FORCE_MODES:
            for k, lo, hi in (
                ("kp_f", 0, 10000),
                ("ki_f", 0, 10000),
                ("i_term_lim", 0, 1e6),
                ("max_step_f", 0.1, 2000),
            ):
                if parse_per_cable(values[k], 1.0, lo, hi) is None:
                    return f"逐缆参数 {k} 非法"
            if self._force_trim_sign() is None:
                return "电机方向标定无效"
        if not self._effective_flimits()[2]:
            return "张力阈值非法，需 0 ≤ 下限 < 张力上限 < 直停上限 ≤ 200 N"
        return None

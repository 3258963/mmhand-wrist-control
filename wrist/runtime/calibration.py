"""角度零点、绳长标定、磁编滤波与姿态换算。"""

from __future__ import annotations

import math
import time
from datetime import datetime

import wrist.geometry.model as geometry
import wrist.recording.export as exports
from wrist.channels import WRIST_ENCODERS
from wrist.control.coordinates import pitch_model_deg
from wrist.control.position import (
    K_NOMINAL_ABS,
    MODEL_AXIS_SIGN,
    SPOOL_RADIUS_M,
    WristCalib,
    parse_wrist_calib,
)
from wrist.feedback.link import filter_axis
from wrist.geometry.model import PITCH, ROLL
from wrist.settings import AXIS_SIGN, K_DEFAULT_SIGN, SERVO_TARGETS


class CalibrationMixin:
    def _set_baseline_from_current(self, j: int) -> None:
        """优先用滤波值设零位，未预热时回退到原始读数。按一圈 16384 计数保存。"""
        v = self._enc_filt_raw.get(j)
        if v is None:
            v = self.channels[f"enc_raw_{j}"].buf.last()
        if not math.isfinite(v):
            self.angle_baseline[j] = None
            self._angle_baseline_raw[j] = None
        else:
            self._angle_baseline_raw[j] = int(round(v)) % 16384
            self.angle_baseline[j] = self._axis_deg(j, self._angle_baseline_raw[j])

    def _set_angle_baseline_now(self, axis=None) -> None:
        """axis: 16=仅ROLL, 17=仅PITCH, None=双轴。落盘：重启后自动恢复零位。"""
        if self.cl_enabled and self._cl_mode != "position":
            self._stop_closed_loop("角度基准已更改", popup=False)
        for j in (axis,) if axis in WRIST_ENCODERS else (16, 17):
            self._set_baseline_from_current(j)
        if self.cl_enabled and self._cl_mode == "position":
            # 运行中重新归零：读数平移了，origin 必须跟着走（软限幅的基准）。
            # 位置环本身是"每拍从实测出发"的增量式，不需要额外的参考位姿。
            for m in SERVO_TARGETS:
                v = self.channels[f"m{m}_abs"].buf.last()
                if v is not None and not math.isnan(v):
                    self._motor_origin[m] = int(v)
        self._save_layout()  # 角度基准随布局保存。
        self._ctrl_status("📐 基准已更新为当前 ROLL/PITCH 角度（已保存，重启自动恢复）", log=False)

    def _on_record_toggled(self, checked: bool) -> None:
        if checked:
            if not self.cl_enabled:
                self._ctrl_status("记录就绪：闭环启动后按 100Hz 记录（先做慢速单轴扫掠）")
            return
        self._finalize_calib_rec()

    def _record_calib_row(self, roll: float, pitch: float) -> None:
        """_cl_tick 每拍调用：累积一行（角度/电机/张力 + R/n/τ/trim/ω/flags）。"""
        now = time.perf_counter()
        if self._calib_rec is None:
            self._calib_rec = {
                "t0": now,
                "t": [],
                "roll": [],
                "pitch": [],
                "m27": [],
                "m28": [],
                "m29": [],
                "f1": [],
                "f2": [],
                "f3": [],
                "rr1": [],
                "rr2": [],
                "rr3": [],
                "rp1": [],
                "rp2": [],
                "rp3": [],
                "n1": [],
                "n2": [],
                "n3": [],
                "tau_r": [],
                "tau_p": [],
                "trim1": [],
                "trim2": [],
                "trim3": [],
                "omega_r": [],
                "omega_p": [],
                "mode": [],
                "flags": [],
            }
            self._rec_prev = None
        rec = self._calib_rec
        rec["t"].append(now - rec["t0"])
        rec["roll"].append(roll)
        rec["pitch"].append(pitch)
        fb = getattr(self._tick, "feedback", None) or self._capture_feedback()
        for (_, value), key in zip(fb.motor, ("m27", "m28", "m29")):
            rec[key].append(value)
        f_stale = fb.tension_error() is not None
        fvals = (math.nan,) * 3 if f_stale else fb.tension[1]
        for i, key in enumerate(("f1", "f2", "f3")):
            rec[key].append(fvals[i])

        geo = self._force_geo(roll, pitch)
        if geo is not None:
            out, nd = geo
            for i in range(3):
                rec[f"rr{i + 1}"].append(out.r_m[ROLL][i] * 1000.0)
                rec[f"rp{i + 1}"].append(out.r_m[PITCH][i] * 1000.0)
                rec[f"n{i + 1}"].append(nd[i] if nd is not None else math.nan)
            if not any(math.isnan(v) for v in fvals):
                rec["tau_r"].append(sum(out.r_m[ROLL][i] * fvals[i] for i in range(3)))
                rec["tau_p"].append(sum(out.r_m[PITCH][i] * fvals[i] for i in range(3)))
            else:
                rec["tau_r"].append(math.nan)
                rec["tau_p"].append(math.nan)
            flags = (
                (1 if out.low_pitch_zone else 0)
                | (2 if not out.angle_in_range else 0)
                | (4 if f_stale else 0)
            )
        else:
            for i in range(3):
                rec[f"rr{i + 1}"].append(math.nan)
                rec[f"rp{i + 1}"].append(math.nan)
                rec[f"n{i + 1}"].append(math.nan)
            rec["tau_r"].append(math.nan)
            rec["tau_p"].append(math.nan)
            flags = 8 | (4 if f_stale else 0)

        for i in range(3):
            rec[f"trim{i + 1}"].append(self._force_trim[i])
        prev = getattr(self, "_rec_prev", None)
        if prev is not None and now - prev[0] > 1e-6:
            dt = now - prev[0]
            rec["omega_r"].append((roll - prev[1]) / dt)
            rec["omega_p"].append((pitch - prev[2]) / dt)
        else:
            rec["omega_r"].append(math.nan)
            rec["omega_p"].append(math.nan)
        self._rec_prev = (now, roll, pitch)
        rec["mode"].append(
            {
                "position": 0,
                "tension": 1,
                "tight": 2,
                "force": 3,
                "impedance": 4,
                "c1_position": 5,
            }.get(self._cl_mode, -1)
        )
        rec["flags"].append(flags)

    def _finalize_calib_rec(self) -> None:
        rec = self._calib_rec
        self._calib_rec = None
        if rec is None or len(rec["t"]) < 10:
            if rec is not None:
                self._ctrl_status("标定记录已取消（不足 10 行）")
            return
        name = "wrist_calib_capture_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
        path = exports.dump_csv(
            name,
            header=[
                "roll_deg",
                "pitch_deg",
                "m27_abs",
                "m28_abs",
                "m29_abs",
                "f1_n",
                "f2_n",
                "f3_n",
                "rr_c1_mm",
                "rr_c2_mm",
                "rr_c3_mm",
                "rp_c1_mm",
                "rp_c2_mm",
                "rp_c3_mm",
                "n1",
                "n2",
                "n3",
                "tau_roll_nm",
                "tau_pitch_nm",
                "trim1_c",
                "trim2_c",
                "trim3_c",
                "omega_roll_dps",
                "omega_pitch_dps",
                "mode_code",
                "flags",
            ],
            t=rec["t"],
            columns=[
                rec["roll"],
                rec["pitch"],
                rec["m27"],
                rec["m28"],
                rec["m29"],
                rec["f1"],
                rec["f2"],
                rec["f3"],
                rec["rr1"],
                rec["rr2"],
                rec["rr3"],
                rec["rp1"],
                rec["rp2"],
                rec["rp3"],
                rec["n1"],
                rec["n2"],
                rec["n3"],
                rec["tau_r"],
                rec["tau_p"],
                rec["trim1"],
                rec["trim2"],
                rec["trim3"],
                rec["omega_r"],
                rec["omega_p"],
                rec["mode"],
                rec["flags"],
            ],
        )
        if path is None:
            self._ctrl_status("标定记录落盘失败（路径校验不过）")
            return
        self._ctrl_status(
            f"💾 标定记录 {len(rec['t'])} 行 → {name}；"
            f"识别：python -m tools.identify_wrist_calib run_data/scope_exports/{name}"
        )

    def _default_wrist_calib(self) -> WristCalib:
        """按卷筒半径计算 k 的幅值，方向取 K_DEFAULT_SIGN，角度偏移默认零。"""
        return WristCalib([s * n for s, n in zip(K_DEFAULT_SIGN, K_NOMINAL_ABS)], [0.0, 0.0])

    def _load_wrist_calib(self, quiet: bool = False) -> None:
        """载入 wrist_calib.json；文件不存在/无效时用内建默认（不再要求手点）。

        `wrist_calib.json` 可覆盖逐缆 k 及零偏 δ。收绳方向由 k 的符号推导。
        quiet=True 供启动自动载入：不写状态行，免得盖掉开机提示。
        """
        data = exports.load_named_json("wrist_calib.json")
        if not data:
            self.wrist_calib = self._default_wrist_calib()
            self._refresh_trim_sign_display()
            k = self.wrist_calib.k_counts_per_m
            self.cl_calib_label.setText(
                f"标定：内建默认 k=[{k[0]:+.6g},{k[1]:+.6g},{k[2]:+.6g}] c/m"
                f"  δ=[+0.00,+0.00]°（请核对卷筒半径与收绳方向）"
            )
            return
        calib, err = parse_wrist_calib(data)
        if calib is None:
            self.wrist_calib = self._default_wrist_calib()
            self._refresh_trim_sign_display()
            self.cl_calib_label.setText(
                f"标定：文件无效（{err}）→ 用内建默认（卷筒半径和默认方向）"
            )
            return
        self.wrist_calib = calib
        k = calib.k_counts_per_m
        d = calib.zero_offset_deg
        nominal = all(abs(abs(v) - n) <= max(1.0, n * 1e-4) for v, n in zip(k, K_NOMINAL_ABS))
        # 符号只做"翻译"，不下结论（k 的定义是 Δcounts = k·Δl ⇒ k>0 该路 counts↑=放绳）。
        # 符号是逐路的：同一台架也可能某一路电机反向安装，所以不搞"三路必须同号"。
        dirs = ["收绳" if v < 0 else "放绳" for v in k]
        if dirs[0] == dirs[1] == dirs[2]:
            sign_txt = f"按 k 符号：counts↑={dirs[0]}"
        else:
            sign_txt = "按 k 符号：" + " ".join(f"C{i + 1}↑={dirs[i]}" for i in range(3))
        self._refresh_trim_sign_display()
        self.cl_calib_label.setText(
            f"标定 k=[{k[0]:+.6g},{k[1]:+.6g},{k[2]:+.6g}] c/m  δ=[{d[0]:+.2f},{d[1]:+.2f}]°"
            + (
                f"（标称 k：绕线半径 {SPOOL_RADIUS_M[0] * 1000:.1f}/"
                f"{SPOOL_RADIUS_M[1] * 1000:.1f}/{SPOOL_RADIUS_M[2] * 1000:.1f}mm"
                f" + 4096 c/圈，固定值）"
                if nominal
                else "（已识别）"
            )
            + f"  {sign_txt}"
        )
        if not quiet:
            self._ctrl_status("📥 已载入腕部标定（%s）；trim 方向已按 −sign(k) 自动同步" % sign_txt)

    def _refresh_trim_sign_display(self) -> None:
        """把推导出的 trim 方向写进只读框（纯显示，不参与控制）。"""
        ed = self.cl_edits.get("trim_sign") if hasattr(self, "cl_edits") else None
        if ed is None:
            return
        ts = self._force_trim_sign()
        if ts is None:
            ed.setText("—（k 未就绪）")
        else:
            ed.setText(",".join(str(v) for v in ts))

    def _wrist_pose_now(self, feedback=None):
        """当前腕部反馈位姿 (roll_deg, pitch_deg) | None（J16/J17 缺数据或未归零）。"""
        vals = []
        fb = feedback or getattr(self._tick, "feedback", None)
        if fb is None and getattr(self.rx_thread, "feedback", None) is not None:
            fb = self._capture_feedback()
        for j in WRIST_ENCODERS:
            raw = fb.encoder[j - 16][2] if fb is not None else self._enc_filt_raw.get(j)
            base = self.angle_baseline.get(j)
            if raw is None or base is None:
                return None
            vals.append(self._angle_delta(self._axis_deg(j, raw), base))
        return vals

    def _r_at_current(self):
        """当前位姿的几何 R 求值（模型系，与 `_force_geo` 同一套换算）。

        返回 (roll_deg, pitch_deg, WristModelOut, roll_rad, pitch_rad) | None——
        rad 为 θ_model（已加 δ），供 geometry.positive_null_direction 等复用。

        修正：原来这里漏了 `MODEL_AXIS_SIGN[0]`（roll 换号），
        于是观测台的 R 矩阵表用的是"镜像 roll"的几何，和力控实际用的 R 不一致
        （同一时刻两处显示的 R 不同号 → 越看越乱）。现在与 `_force_geo` 对齐。
        """
        pose = self._wrist_pose_now()
        if pose is None:
            return None
        roll_deg, pitch_deg = pose
        dr, dp = self.wrist_calib.zero_offset_deg if self.wrist_calib is not None else (0.0, 0.0)
        rr = math.radians(MODEL_AXIS_SIGN[0] * roll_deg + dr)
        pr = math.radians(pitch_model_deg(pitch_deg) + dp)
        out = geometry.wrist_eval(rr, pr)
        if not out.math_valid:
            return None
        return roll_deg, pitch_deg, out, rr, pr

    def _encoder_filter_update(self, j: int, raw: float) -> None:
        """中值5 + EMA + 过圈解绕（实现见 wrist.feedback.filter，可移植模块）。

        先把 raw 在 counts 域解绕到上一滤波值所在圈，跨 0/16383 绕回点时
        滤波输出与下游角度差全程连续。角度消费端用 _enc_filt_raw——解绕后
        数值可能暂时超出 0..16383，_axis_deg/_angle_delta 的 mod 折回是正确
        的；raw 曲线/表格用通道原值，不受影响。"""
        self._enc_filt_raw[j] = filter_axis(self._axis_filter[j], self._enc_filt_raw.get(j), raw)

    @staticmethod
    def _enc_deg(raw: float) -> float:
        """14bit 磁编：一圈 360° = 16384 counts（1 count = 0.022°）。"""
        return ((raw / 16384.0 * 360.0) + 180.0) % 360.0 - 180.0

    @staticmethod
    def _axis_deg(j: int, raw: float) -> float:
        """腕部轴角：应用 J16/J17 方向符号（显示/闭环统一约定）。"""
        return ((raw / 16384.0 * 360.0 + 180.0) % 360.0 - 180.0) * AXIS_SIGN.get(j, 1.0)

    @staticmethod
    def _angle_delta(cur: float, base: float) -> float:
        """最短角差（±180° 内），避免跨绕回点时 Δ 跳变。"""
        return (cur - base + 180.0) % 360.0 - 180.0

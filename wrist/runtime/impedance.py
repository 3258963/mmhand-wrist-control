"""阻抗外环与分轴阶跃整定。"""

from __future__ import annotations

import math
import time

import wrist.control.impedance as impedance_law
from wrist.control.impedance import IMP_NO_TARGET, WristImpedanceParams, gravity_tau_sine
from wrist.paths import RUN_DATA


class ImpedanceMixin:
    def _tau_ff(self, roll: float, pitch: float):
        """按面板的 90° 重力矩幅值和当前姿态计算前馈（N·m）。"""
        return gravity_tau_sine(
            self._cl_fval("tau_ff_r", 0.0, -10.0, 10.0),
            self._cl_fval("tau_ff_p", 0.0, -10.0, 10.0),
            roll,
            pitch,
        )

    def _imp_deadband(self) -> float:
        """优先用阻抗页的角度死区。留空时沿用位置页设置，单位为度。"""
        base = self._cl_fval("deadband", 0.3, 0.0, 10.0)
        return self._cl_fval("imp_deadband", base, 0.0, 10.0)

    def _impedance_params(self, roll: float = 0.0, pitch: float = 0.0):
        """按当前姿态计算重力项并读取阻抗增益和两轴力矩上限。"""
        try:
            tau_ff = self._tau_ff(roll, pitch)
            return WristImpedanceParams(
                k_roll=self._cl_fval("k_roll", 0.5, 0.0, 100.0),
                k_pitch=self._cl_fval("k_pitch", 0.5, 0.0, 100.0),
                d_roll=self._cl_fval("d_roll", 0.0, 0.0, 100.0),
                d_pitch=self._cl_fval("d_pitch", 0.0, 0.0, 100.0),
                tau_ff=tau_ff,
                tau_r_max=self._cl_fval("tau_r_max", 0.0, 0.0, 100.0),
                tau_p_max=self._cl_fval("tau_p_max", 0.0, 0.0, 100.0),
                deadband_deg=self._imp_deadband(),
            )
        except (ValueError, KeyError):
            return None

    def _imp_auto_targets(self):
        """按 `wrist.tuning.impedance` 序列给本拍目标角；一轮跑完就分析+改参+进下一轮。

        Returns:
            (roll_tgt, pitch_tgt) 或 None（None = 本轮结束/出错，调用方直接 return）
        """
        import wrist.tuning.impedance as _it

        if self._imp_auto_t0 is None:
            self._imp_auto_t0 = time.perf_counter()
            self._imp_auto_rows = 0
            self._imp_log_open()
            self._imp_auto_axes = self._torque_axes()
        if (
            self._imp_log_fp is None
            or not any(self._imp_auto_axes)
            or self._imp_auto_axes != self._torque_axes()
        ):
            self._stop_closed_loop("阻抗调参记录不可用、未选参与轴或参与轴已变更")
            return None
        t = time.perf_counter() - self._imp_auto_t0
        idx, name, kind, axis, tgt, local = _it.command_at(t)
        # 档切换：写一行分隔日志
        if idx != getattr(self, "_imp_auto_stage", -1):
            self._imp_auto_stage = idx
            self._autotune_log(f"🤖 阻抗调参 档{idx} {name}（目标 {tgt:+.1f}°）")
        roll_tgt = tgt if axis == _it.ROLL else 0.0
        pitch_tgt = tgt if axis == _it.PITCH else 0.0
        if t >= _it.total_seconds():
            self._imp_auto_finish()
            return None
        return roll_tgt, pitch_tgt

    def _imp_log_open(self) -> None:
        folder = RUN_DATA / "imp"
        try:
            folder.mkdir(parents=True, exist_ok=True)
            path = str(folder / time.strftime("imp_%Y%m%d_%H%M%S.csv"))
            self._imp_log_fp = open(path, "w", encoding="utf-8", newline="")
            self._imp_log_path = path
            self._imp_log_fp.write("# 阻抗自动调参 " + time.strftime("%Y-%m-%d %H:%M:%S") + "\n")
            self._imp_log_fp.write(
                "# k_roll=%s k_pitch=%s d_roll=%s d_pitch=%s\n"
                % (
                    self._cl_fval("k_roll", 1.0, 0.0, 100.0),
                    self._cl_fval("k_pitch", 1.0, 0.0, 100.0),
                    self._cl_fval("d_roll", 0.0, 0.0, 100.0),
                    self._cl_fval("d_pitch", 0.0, 0.0, 100.0),
                )
            )
            self._imp_log_fp.write(
                "t_s,stage,roll_tgt,pitch_tgt,roll_deg,pitch_deg,"
                "tau_roll,tau_pitch,alpha,trim1,trim2,trim3,request_r,request_p,allocated_r,allocated_p,alpha_cap\n"
            )
        except OSError:
            self._imp_log_fp = None
            self._imp_log_path = None

    def _imp_log_row(self, roll_tgt: float, pitch_tgt: float, tau) -> None:
        fp = getattr(self, "_imp_log_fp", None)
        if fp is None:
            return
        try:
            if tau is None:
                return
            fp.write(
                "%.4f,%d,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,%.4f,%.0f,%.0f,%.0f,%.5f,%.5f,%.5f,%.5f,%.4f\n"
                % (
                    time.perf_counter() - self._imp_auto_t0,
                    getattr(self, "_imp_auto_stage", 0),
                    roll_tgt,
                    pitch_tgt,
                    getattr(self, "_imp_roll_now", 0.0),
                    getattr(self, "_imp_pitch_now", 0.0),
                    tau[0],
                    tau[1],
                    getattr(self, "_imp_alpha", 1.0),
                    self._force_trim[0],
                    self._force_trim[1],
                    self._force_trim[2],
                    *self._imp_tau,
                    *self._allocated_tau,
                    self._cl_fval("alpha_cap", 1.0, 0.05, 1.0),
                )
            )
        except (OSError, TypeError, IndexError):
            self._stop_closed_loop("阻抗记录写入失败，停止自动调参")

    def _imp_auto_finish(self) -> None:
        """一轮结束：关文件 → 算指标 → 改 K/D → 应用 → 下一轮或收敛。"""
        import wrist.tuning.impedance as _it

        try:
            if self._imp_log_fp is not None:
                self._imp_log_fp.close()
        except OSError:
            pass
        self._imp_log_fp = None
        path = getattr(self, "_imp_log_path", None)
        rounds = int(getattr(self, "_imp_auto_rounds", 3))
        rnd = getattr(self, "_imp_auto_round", 0) + 1
        self._imp_auto_round = rnd
        auto_apply = bool(getattr(self, "_imp_auto_apply", True))
        try:
            _meta, data = _it.read_csv(path) if path else (None, None)
            k_r = self._cl_fval("k_roll", 1.0, 0.0, 100.0)
            k_p = self._cl_fval("k_pitch", 1.0, 0.0, 100.0)
            m = _it.metrics(data, k_r, k_p) if data else []
        except (OSError, ValueError):
            m = []
        expected = {
            i
            for i, (_, kind, axis, _) in enumerate(_it.stages())
            if kind == _it.KIND_STEP and self._imp_auto_axes[axis]
        }
        completed = {
            row["stage"]
            for row in m
            if any(entry["axis"] == row["axis"] and "tau_ss" in entry for entry in row["axes"])
        }
        if not expected or not expected.issubset(completed):
            self._stop_closed_loop("阻抗调参数据不完整，保留原增益")
            return
        if auto_apply:
            cur = {
                "k": [k_r, k_p],
                "d": [
                    self._cl_fval("d_roll", 0.0, 0.0, 100.0),
                    self._cl_fval("d_pitch", 0.0, 0.0, 100.0),
                ],
                "tau_ff": [
                    self._cl_fval("tau_ff_r", 0.0, -10.0, 10.0),
                    self._cl_fval("tau_ff_p", 0.0, -10.0, 10.0),
                ],
            }
            new, notes, conv = _it.tune(
                m, cur, max_rounds_hit=(rnd >= rounds), enabled=self._imp_auto_axes
            )
            for i, on in enumerate(self._imp_auto_axes):
                if not on:
                    new["k"][i], new["d"][i] = cur["k"][i], cur["d"][i]
                elif i < len(notes):
                    self._autotune_log("🤖 " + notes[i])
            if rnd < rounds and not conv:
                self._queue_gains(self._autotune_apply_imp, new)
                self._imp_auto_t0 = None
                self._imp_auto_stage = -1
                self._autotune_log(f"🔁 阻抗调参进入第 {rnd + 1}/{rounds} 轮")
                return
            self._autotune_log("✅ 阻抗调参收敛/用完轮次")
        self._imp_auto_on = False
        self._stop_closed_loop("🤖 阻抗自动调参完成")

    def _autotune_apply_imp(self, g) -> None:
        import wrist.tuning.impedance as _it

        for key, val in (
            ("k_roll", g["k"][0]),
            ("k_pitch", g["k"][1]),
            ("d_roll", g["d"][0]),
            ("d_pitch", g["d"][1]),
        ):
            self.cl_edits[key].setText(_it.fmt([val]))

    def _cl_tick_impedance(self, roll: float, pitch: float) -> None:
        """按角度误差和角速度估计生成界面力矩，交给力矩模式分配。"""
        ip = self._impedance_params(roll, pitch)
        if ip is None:
            self._stop_closed_loop("阻抗控制：参数非法")
            return
        roll_tgt = self._cl_fval("roll_tgt", 0.0, -90.0, 90.0)
        pitch_tgt = self._cl_fval("pitch_tgt", 0.0, -90.0, 90.0)
        if getattr(self, "_imp_auto_on", False):
            _r = self._imp_auto_targets()
            if _r is None:
                return
            roll_tgt, pitch_tgt = _r
            self._imp_roll_now, self._imp_pitch_now = roll, pitch
        # 刚度使用滤波角，阻尼用原始磁编新帧差分。速度滤波器自行处理折返与重复帧。
        fb = self._tick.feedback
        r, p = fb.encoder
        w_roll, w_pitch = self._imp_rate.update(
            self._axis_deg(16, r[1]), self._axis_deg(17, p[1]), min(r[0], p[0])
        )
        d_roll, d_pitch = -w_roll, -w_pitch
        self._imp_omega = (w_roll, w_pitch)
        # D 项这一拍实际贡献的力矩（deadband 对 D 无影响），供状态行拆分显示
        _d2r = math.pi / 180.0
        self._imp_d_tau = (ip.d_roll * d_roll * _d2r, ip.d_pitch * d_pitch * _d2r)
        tau_r, tau_p, fl = impedance_law.wrist_impedance_torque(
            ip, roll, pitch, roll_tgt, pitch_tgt, d_roll, d_pitch
        )
        if fl & IMP_NO_TARGET:
            self._stop_closed_loop("阻抗控制：位置/目标含非有限值")
            return
        enabled = self._torque_axes()
        self._imp_tau = tuple(v if on else 0.0 for v, on in zip((tau_r, tau_p), enabled))
        self._imp_flags = fl
        self._imp_d_tau = tuple(v if on else 0.0 for v, on in zip(self._imp_d_tau, enabled))
        self._imp_ff = tuple(v if on else 0.0 for v, on in zip(ip.tau_ff, enabled))
        self._imp_targets = roll_tgt, pitch_tgt
        self._pose_command = (fb.now, roll_tgt, pitch_tgt, None)
        self._cl_tick_force(roll, pitch)

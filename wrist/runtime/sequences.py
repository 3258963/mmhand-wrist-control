"""正弦扫描、测试序列和整定参数的应用。"""

from __future__ import annotations

import math
import time

import wrist.tuning.hybrid as hybrid_autotune
import wrist.tuning.impedance as wrist_imp_tune
import wrist.tuning.tension as wrist_autotune
from wrist.channels import MOTOR_FOR_CABLE
from wrist.ui.diagnostics import AutoTuneWindow


class SequencesMixin:
    def _sweep_key(self) -> str:
        idx = self.sweep_axis.currentIndex()
        return "roll_tgt" if idx == 0 else "pitch_tgt"

    def _sweep_seed(self) -> None:
        """按当前两个目标框播种：中心=当前目标，单轴也用它做起点。"""

        def _f(key: str) -> float:
            try:
                return float(self.cl_edits[key].text().strip().replace("−", "-"))
            except ValueError:
                return 0.0

        self._sweep_center = (_f("roll_tgt"), _f("pitch_tgt"))
        idx = self.sweep_axis.currentIndex()
        if idx == 2 and self.sweep_center0.isChecked():
            self._sweep_center = (0.0, 0.0)  # 过零对称：正负都扫到
        self._sweep_phase = 0.0
        self._sweep_ts = None

    def _on_sweep_toggled(self, on: bool) -> None:
        if not on:
            self._ctrl_status("扫掠已停（目标保持当前值）")
            return
        self._sweep_seed()
        if not self.cl_enabled:
            self._ctrl_status("扫掠已就绪：启动闭环后开始走波形（三角=录标定 / 正弦=跟随测试）")
        else:
            self._ctrl_status("扫掠运行中：目标框被自动改写，取消勾选停止")

    def _on_sweep_axis_changed(self, _index: int) -> None:
        """扫掠中切轴：按新轴目标框重新播种 + 相位归零。"""
        self._sweep_seed()
        self._sync_sweep_widgets()

    def _sync_sweep_widgets(self) -> None:
        """按「轴」禁用无关控件 + 刷新右侧「生效：…」提示。

        去掉三角波后，这里只按轴开关 PITCH 幅值：
        · 单轴（ROLL/PITCH）：PITCH 幅值不生效；
        · 双轴正弦：PITCH 幅值生效。
        频率 / ROLL 幅值永远生效（不再有"被波形禁用"这一说）。
        """
        idx = self.sweep_axis.currentIndex()
        dual = idx == 2
        amp_p = getattr(self, "sweep_amp_p", None)
        if amp_p is not None:
            amp_p.setEnabled(dual)
        lbl = getattr(self, "sweep_active_label", None)
        if lbl is not None:
            try:
                axis = self.sweep_axis.currentText()
                txt = (
                    f"生效：{axis} · {self.sweep_freq.value():g} Hz"
                    f" · 幅值 {self.sweep_amp.value():g}°"
                )
                if dual:
                    txt += f"/{self.sweep_amp_p.value():g}°"
                lbl.setText(txt)
            except (AttributeError, RuntimeError):
                pass

    def _sweep_tick(self, dt: float | None = None) -> None:
        """按实际 dt 推进单轴或双轴正弦目标。可传入固定步长复现实验。"""
        if not (self.cl_enabled and self.sweep_check.isChecked()):
            return
        now = time.monotonic()
        last = getattr(self, "_sweep_ts", None)
        self._sweep_ts = now
        if dt is None:
            # 首拍按标称 50ms；卡顿/挂起时钳到 0.2s，别让相位一次跳半圈
            dt = 0.05 if last is None else min(max(now - last, 0.001), 0.2)
        lim = self._cl_fval("limit", 25.0, 1.0, 90.0)
        self._sweep_phase = self._sweep_phase + 2.0 * math.pi * self.sweep_freq.value() * dt
        self._sweep_phase %= 2.0 * math.pi
        s = math.sin(self._sweep_phase)
        amp = min(self.sweep_amp.value(), lim)
        if self.sweep_axis.currentIndex() == 2:  # 双轴正弦（同相位）
            ap = min(self.sweep_amp_p.value(), lim)
            r = max(-lim, min(lim, self._sweep_center[0] + amp * s))
            p = max(-lim, min(lim, self._sweep_center[1] + ap * s))
            self.cl_edits["roll_tgt"].setText(f"{r:+.2f}")
            self.cl_edits["pitch_tgt"].setText(f"{p:+.2f}")
            return
        v = max(-lim, min(lim, amp * s))
        self.cl_edits[self._sweep_key()].setText(f"{v:+.2f}")

    def _auto_next_round(self, p) -> bool:
        """一轮跑完后：算指标 → 改增益 → 决定是否再来一轮。

        Returns:
            True  = 已切换到下一轮（调用方直接 return，继续跑）
            False = 结束（调用方去停环）
        """
        path = getattr(self, "_sine_log_path", None)
        self._sine_log_close()
        rnd = getattr(self, "_auto_round", 0)
        try:
            max_rounds = int(max(1.0, min(6.0, self._cl_fval("auto_rounds", 3.0, 1.0, 6.0))))
        except (TypeError, ValueError):
            max_rounds = 3
        stages = []
        try:
            meta, data = wrist_autotune.read_csv(path) if path else (None, None)
            if data:
                stages = wrist_autotune.metrics(data)
        except (OSError, ValueError):
            stages = []
        if not stages:
            self._ctrl_status("⚠ 自动调参：本轮数据读不到 → 结束", log=True)
            return False
        cur = {
            "kp": [float(x) for x in (p.kp3 or [p.kp] * 3)],
            "ki": [float(x) for x in (p.ki3 or [p.ki] * 3)],
            "itl": [float(x) for x in (p.i_term_lim3 or [p.i_term_lim] * 3)],
        }
        new, notes, conv = wrist_autotune.tune(stages, cur, max_rounds_hit=(rnd + 1 >= max_rounds))
        try:
            self._safety(
                "AUTOTUNE_ROUND",
                round=rnd + 1,
                max_rounds=max_rounds,
                converged=int(conv),
                kp=wrist_autotune.fmt(new["kp"]),
                ki=wrist_autotune.fmt(new["ki"]),
                itl=wrist_autotune.fmt(new["itl"]),
            )
        except Exception:
            pass
        for note in notes:
            self._ctrl_status("🤖 " + note, log=True)
        if not getattr(self, "_tension_auto_apply", True):
            return False
        if conv:
            self._ctrl_status("✅ 自动调参收敛（增益变化已小于阈值）", log=True)
            return False
        if rnd + 1 >= max_rounds:
            self._ctrl_status(f"⏹ 自动调参用完 {max_rounds} 轮", log=True)
            return False
        # 把新增益写回界面（GUI 线程），等一拍让快照刷新，再开下一轮
        self._queue_gains(self._apply_autotune_gains, new)
        self._force_state.reset()
        self._tension_state.reset()
        self._force_base = [self._motor_pos_now(m) for m in MOTOR_FOR_CABLE]
        self._force_trim = [0.0, 0.0, 0.0]
        self._auto_t0_pc = None
        self._auto_stage = -1
        self._auto_kind = ""
        self._auto_round = rnd + 1
        self._ctrl_status(
            f"🔁 进入第 {self._auto_round + 1}/{max_rounds} 轮（增益已更新）", log=True
        )
        return True

    def _queue_gains(self, apply, gains):
        """新一轮在 GUI 确认同一会话的参数快照后开始。"""
        self._gain_pending = True
        session = self._cl_loop

        def commit():
            if (
                not self.cl_enabled
                or self._cl_loop is not session
                or self._cl_stop_request is not None
            ):
                return
            try:
                apply(gains)
                self._refresh_cl_param_cache()
                if self._cl_mode != "impedance":
                    self._sine_log_open()
            except Exception as exc:
                self._stop_closed_loop(f"自动调参写入失败：{exc}")
            finally:
                self._gain_pending = False

        self._ui_call(commit)

    def _apply_autotune_gains(self, g) -> None:
        """把新增益写进输入框（必须在 GUI 线程，由 `_ui_call` 投递）。"""
        try:
            f = wrist_autotune.fmt
            self.cl_edits["kp_f"].setText(f(g["kp"]))
            self.cl_edits["ki_f"].setText(f(g["ki"]))
            self.cl_edits["i_term_lim"].setText(f(g["itl"]))
            self._refresh_cl_param_cache()
        except (KeyError, AttributeError):
            pass

    def _open_autotune_window(self) -> None:
        """打开/前置「自动调参」小窗口。"""
        w = getattr(self, "_autotune_win", None)
        if w is None:
            w = AutoTuneWindow(self)
            self._autotune_win = w
        else:
            w.reload_from_main()
        w.show()
        w.raise_()
        w.activateWindow()

    def autotune_snapshot(self) -> dict:
        """给 AutoTuneWindow 读的当前参数（主界面的框）。"""
        out = {}
        for key in (
            "kp_f",
            "ki_f",
            "i_term_lim",
            "max_step_f",
            "k_roll",
            "k_pitch",
            "d_roll",
            "d_pitch",
            "tau_r_max",
            "tau_p_max",
            "imp_deadband",
            "preload",
        ):
            ed = self.cl_edits.get(key)
            out[key] = ed.text() if ed is not None else ""
        out["mode"] = getattr(self, "_cl_mode", "tension")
        return out

    def autotune_apply(self, values: dict) -> None:
        """小窗口 → 主界面（手填也能生效）。"""
        for key, val in values.items():
            ed = self.cl_edits.get(key)
            if ed is not None and str(val).strip():
                ed.setText(str(val))
        self._refresh_cl_param_cache()

    def autotune_start(self, loop: str, rounds: int, auto_apply: bool) -> str:
        """从窗口启动对应环的自动调参；返回给窗口显示的一句话。"""
        rounds = max(1, min(6, int(rounds)))
        if loop == "imp":
            if self._cl_mode != "impedance":
                return "请先把主界面模式切到「阻抗控制」"
            if self.cl_enabled:
                return "已经在跑了，先停环"
            self._imp_auto_rounds = rounds
            self._imp_auto_apply = auto_apply
            self._imp_auto_round = 0
            self._imp_auto_t0 = None
            self._imp_auto_stage = -1
            self._imp_auto_on = True
            if not any(self._torque_axes()):
                self._imp_auto_on = False
                return "阻抗调参至少需启用一轴"
            msg = (
                f"阻抗调参开始：{rounds} 轮 × {wrist_imp_tune.total_seconds():g}s"
                "（启用轴基准 0°，按既定阶跃序列）"
            )
            self._autotune_log("🤖 " + msg)
            self._on_cl_enable_and_run()
            return msg
        # 张力环
        if self._cl_mode != "tension":
            return "请先把主界面模式切到「张力控制」"
        if self.cl_enabled:
            return "已经在跑了，先停环"
        self._tension_auto_apply = auto_apply
        self.cl_edits["auto_rounds"].setText(str(rounds))
        self._auto_round = 0
        self._auto_t0_pc = None
        self._auto_stage = -1
        self.cl_auto_tune_check.setChecked(True)
        msg = f"张力调参开始：{rounds} 轮 × {wrist_autotune.total_seconds():g}s"
        self._autotune_log("🤖 " + msg)
        self._on_cl_enable_and_run()
        return msg

    def autotune_stop(self) -> str:
        self._want_closed_loop = False
        self._imp_auto_on = False
        if self.cl_enabled:
            self._stop_closed_loop("🤖 自动调参（窗口）手动停止")
        return "已停止"

    def _on_cl_enable_and_run(self) -> None:
        """窗口里的「开始」：先使能（未使能时）再起环。"""
        try:
            self._toggle_closed_loop()
        except Exception as exc:  # 窗口里要看到失败原因
            self._autotune_log(f"!! 启动失败：{exc!r}")

    def _autotune_log(self, text: str) -> None:
        """自动调参日志：既进小窗口，也进状态行/安全日志。"""
        if not self._in_gui_thread():
            self._ui_call(self._autotune_log, text)
            return
        w = getattr(self, "_autotune_win", None)
        if w is not None:
            try:
                w.append_log(text)
            except Exception:
                pass
        self._ctrl_status(text, log=True)

    def _on_auto_tune_toggled(self, on: bool) -> None:
        """自动调参开/关。与「正弦跟随」互斥。"""
        self._auto_t0_pc = None
        if on:
            if self.cl_tension_sine_check.isChecked():
                self.cl_tension_sine_check.setChecked(False)
            self._sine_log_open()
            self._ctrl_status("🤖 " + wrist_autotune.summary_text(), log=True)
            self._ctrl_status(
                "🤖 自动调参已开：起环后自动跑完 7 档；中途按「停止闭环」即中止并保存", log=False
            )
        else:
            self._sine_log_close()
            self._ctrl_status("⏹ 自动调参已关", log=False)

    def _on_c1_test_toggled(self, on: bool, other) -> None:
        """混合模式的「正弦 / 自动调参」开关。

        两者互斥；也不与张力模式的两个开关联动 —— 它们的被控量完全不同
        （C1 单路 vs 三缆共模），共用一个开关会互相污染。
        """
        self._auto_t0_pc = None
        self._auto_stage = -1
        self._auto_kind = ""
        if on:
            self._sine_t0 = None  # 相位基准归零：从基值起，不跳变
            try:
                if other is not None and other.isChecked():
                    other.setChecked(False)
            except (AttributeError, RuntimeError):
                pass
            self._sine_log_open()
            is_auto = other is getattr(self, "cl_c1_sine_check", None)
            self._ctrl_status(
                ("🧪 混合自动调参已开：" + hybrid_autotune.summary_text().replace("C1", "复位绳"))
                if is_auto
                else "🧪 混合正弦已开。复位绳按张力正弦参数变化，张力幅度填 0 时保持恒定。"
                "「ROLL幅值°/PITCH幅值°」>0 时角度也按「角度Hz」摆"
                "（参数都在本模式行里）",
                log=False,
            )
        else:
            self._sine_log_close()

    def _on_tension_sine_toggled(self, on: bool) -> None:
        """正弦跟随开/关。重开时把相位基准归零 → 从 sin(0)=0 起，不跳变。"""
        self._sine_t0 = None if on else self._sine_t0
        if on:
            if (
                getattr(self, "cl_auto_tune_check", None) is not None
                and self.cl_auto_tune_check.isChecked()
            ):
                self.cl_auto_tune_check.setChecked(False)
            self._sine_log_open()
            self._ctrl_status(
                "🔁 正弦跟随已开：目标 = 基值 + 符号·A·sin(2πft+φ)（t 从闭环内首次运行正弦时算起）",
                log=False,
            )
        else:
            self._sine_log_close()
            self._ctrl_status("⏹ 正弦跟随已关：目标回到常数「C目标N」", log=False)

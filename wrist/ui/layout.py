"""保存和迁移本地布局，导出显示通道。"""

from __future__ import annotations

import math
import threading
from datetime import datetime

from PySide6.QtCore import Qt

import wrist.recording.export as exports
import wrist.ui.theme as AT
from wrist.channels import WRIST_ENCODERS
from wrist.recording.export import EXPORT_DIR, dump_csv_merged
from wrist.settings import SERVO_TARGETS, TENSION_POLL_HZ
from wrist.ui.plot import BUFFER_SECONDS, PLOT_HZ
from wrist.ui.status import PALETTE


class LayoutMixin:
    def _export_csv(self) -> None:
        self.export_btn.setEnabled(False)
        self._ctrl_status("CSV 导出中…", log=False)
        # 快照缓冲数据后在后台线程写文件，避免冻结界面。
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        # tgt 也导出：直控下才有值（见 _send_direct_targets），闭环下由律写。
        servo_fields = ("abs", "tgt", "raw", "speed", "load", "current", "volt", "temp")
        jobs = [
            (
                f"enc_raw_{stamp}.csv",
                [(f"J{j:02d}", self.channels[f"enc_raw_{j}"]) for j in WRIST_ENCODERS],
            ),
            (
                f"servo_M27-29_{stamp}.csv",
                [
                    (f"M{m}_{f}", self.channels[f"m{m}_{f}"])
                    for m in SERVO_TARGETS
                    for f in servo_fields
                ],
            ),
        ]

        def worker():
            try:
                for fname, named_channels in jobs:
                    live = [
                        (name, *ch.buf.series(BUFFER_SECONDS))
                        for name, ch in named_channels
                        if ch.buf.count > 0
                    ]
                    if not live:
                        continue
                    # 必须按各自时间戳并表：ABS/遥测/磁编是三条独立上行流，
                    # 按列尾对齐会让同一行混进不同时刻的量（旧实现实测 12002 行
                    # 里只有 1745 个不同时间戳）。
                    dump_csv_merged(
                        fname, [name for name, _, _ in live], [(name, t, v) for name, t, v in live]
                    )
            finally:
                self.exportFinished.emit()

        threading.Thread(target=worker, daemon=True).start()

    def _export_done(self) -> None:
        self.export_btn.setEnabled(True)
        self._ctrl_status(f"CSV 已导出到 {EXPORT_DIR}")

    def _load_layout(self) -> None:
        data = exports.load_layout_json()
        if not data:
            return
        try:
            saved_checked = [k for k in data.get("checked", []) if k in self.channels]
            for ch in self.channels.values():
                ch.tree_item.setCheckState(
                    0, Qt.Checked if ch.key in saved_checked else Qt.Unchecked
                )
            for key, color in data.get("colors", {}).items():
                ch = self.channels.get(key)
                if ch is not None:
                    ch.color = color
            if "window" in data:
                i = self.window_combo.findText(data["window"])
                if i >= 0:
                    self.window_combo.setCurrentIndex(i)
            self.yauto_check.setChecked(data.get("yauto", True))
            self.norm_check.setChecked(data.get("normalize", False))
            self.abstime_check.setChecked(data.get("abstime", False))
            self.only_online_check.setChecked(data.get("only_online", False))
            self.ramp_check.setChecked(data.get("ramp", True))
            if "ramp_rate" in data:
                self.ramp_rate_spin.setValue(int(data["ramp_rate"]))
            if "step" in data:
                i = self.step_combo.findText(str(data["step"]))
                if i >= 0:
                    self.step_combo.setCurrentIndex(i)
            _ds = data.get("direct_sign")
            if isinstance(_ds, dict):
                for _k, _v in _ds.items():
                    try:
                        self._direct_sign[int(_k)] = float(_v)
                    except (TypeError, ValueError):
                        pass
            for k, v in data.get("cl_params", {}).items():
                if k in self.cl_edits:
                    self.cl_edits[k].setText(str(v))
            self.cl_lead_check.setChecked(bool(data.get("coordinated_lead", False)))
            if self.cl_lead_check.isChecked() or data.get("imp_target_ff_active", False):
                self.cl_edits["ff_len"].setText("0")
            hybrid = data.get("c1_position_params")
            if not isinstance(hybrid, dict):
                hybrid = {
                    k: v
                    for k, v in data.get("cl_params", {}).items()
                    if k in ("c1_pos_target", "c1_pos_kp", "c1_pos_ki", "c1_pos_travel")
                }
            # 旧布局的 pos_ff 同时用于两轴。
            hybrid = {"pos_ff_pitch": hybrid.get("pos_ff", "0"), **hybrid}
            for key, edit in self._c1_position_edits.items():
                if key in hybrid:
                    edit.setText(str(hybrid[key]))
            self._restore_hybrid_settings(data)
            try:
                fmin_txt = self.cl_edits["f_min"].text().strip()
                if fmin_txt and float(fmin_txt) < 0.0:
                    self.cl_edits["f_min"].setText("0")
                    print(
                        f"[layout] fmin={fmin_txt} 无效已归 0（下界禁用）——"
                        "如需松绳检测请在边界行填正数"
                    )
            except (KeyError, ValueError):
                pass
            fp = data.get("force_params")  # 旧版布局遗留键：cl_params 已覆盖，兼容空转
            if isinstance(fp, dict):
                for k, v in fp.items():
                    if k in self.cl_edits:
                        self.cl_edits[k].setText(str(v))
            self._legacy_roll_tau_sign = data.get("legacy_roll_tau_sign")
            if data.get("cl_sign_version") != 2:
                self._legacy_roll_tau_sign = (fp or {}).get(
                    "roll_tau_sign", data.get("cl_params", {}).get("roll_tau_sign")
                )
                for key in ("tau_roll", "tau_pitch"):
                    self.cl_edits[key].setText("0")
            tg = data.get("tension_guard")
            if isinstance(tg, dict):
                self._tension_guard_saved.update(
                    {k: str(v) for k, v in tg.items() if k in ("f_min", "f_max")}
                )
                # 观测台若已开着（罕见：布局重载），把存档回填进当前控件
                if self.tension_fmin_edit is not None:
                    self.tension_fmin_edit.setText(self._tension_guard_saved["f_min"])
                # 将旧观测台和边界行的两份过载值合并，不能因迁移放宽保护。
                legacy = self._tension_guard_saved.pop("f_max", "").strip()
                if legacy:
                    hard = self.cl_edits["fmax_f"]
                    try:
                        if not math.isfinite(float(legacy)) or float(legacy) < float(hard.text()):
                            hard.setText(legacy)
                    except ValueError:
                        hard.setText("")
                self._tension_guard_saved["f_max"] = ""
                self._publish_limits()
            tl = data.get("tension_link")
            if isinstance(tl, dict):
                self._tension_link_saved.update(
                    {k: str(v) for k, v in tl.items() if k in ("port", "baud", "hz")}
                )
                if "tension_link_version" not in data:
                    try:
                        if float(self._tension_link_saved["hz"]) == 250:
                            self._tension_link_saved["hz"] = f"{TENSION_POLL_HZ:g}"
                    except ValueError:
                        pass
            estimate_k = data.get("tension_estimate_k_n_mm")
            if (
                isinstance(estimate_k, list)
                and len(estimate_k) == 2
                and all(isinstance(value, str) for value in estimate_k)
            ):
                self._tension_estimate_k = estimate_k
            if isinstance(data.get("tension_trend"), bool):
                self._tension_trend_on = data["tension_trend"]
            if isinstance(data.get("tension_len_folded"), bool):
                self._tension_len_folded = data["tension_len_folded"]
            mode = data.get("cl_mode")
            mode_index = self.cl_mode_combo.findData(mode) if isinstance(mode, str) else -1
            if mode_index >= 0:
                self._cl_mode = mode
                self.cl_mode_combo.blockSignals(True)
                self.cl_mode_combo.setCurrentIndex(mode_index)
                self.cl_mode_combo.blockSignals(False)
                self._apply_cl_mode_visibility()
            ch_map = data.get("tension_ch_map")
            if (
                isinstance(ch_map, list)
                and len(ch_map) == 3
                and all(isinstance(c, int) and 1 <= c <= 8 for c in ch_map)
            ):
                self._tension_ch_map = list(ch_map)
            # 主题恢复：先设 AT 再同步下拉与全局样式（不触发保存回调）
            custom = data.get("custom_theme")
            self._custom_theme = custom if isinstance(custom, dict) else None
            AT.set_theme(data.get("theme", "night"), self._custom_theme)
            self._sync_theme_combo()
            self._apply_theme()
            yl = data.get("ylimits")
            if isinstance(yl, list) and len(yl) == 2:
                self._loading_layout = True
                self.ymin_spin.setValue(int(yl[0]))
                self.ymax_spin.setValue(int(yl[1]))
                self._loading_layout = False
            ph = data.get("plot_hz")
            if isinstance(ph, (int, float)) and 5 <= ph <= 120:
                self.plot_hz_combo.blockSignals(True)
                txt = str(int(ph))
                if self.plot_hz_combo.findText(txt) < 0:
                    self.plot_hz_combo.addItem(txt)
                self.plot_hz_combo.setCurrentText(txt)
                self.plot_hz_combo.blockSignals(False)
                self._plot_hz = float(int(ph))
                self._plot_interval_ms = max(1, int(round(1000.0 / int(ph))))
                if getattr(self, "plot_timer", None) is not None:
                    self.plot_timer.setInterval(self._plot_interval_ms)
            if isinstance(data.get("plot_aa"), bool):
                self.aa_check.blockSignals(True)
                self.aa_check.setChecked(data["plot_aa"])
                self.aa_check.blockSignals(False)
                self._set_plot_aa(data["plot_aa"])
            # 双击加的标记线（会话态落盘，重启回到原位）
            hm = data.get("h_markers")
            if isinstance(hm, list):
                self._clear_h_markers()
                for _y in hm[: self._H_MARKER_MAX]:
                    if isinstance(_y, (int, float)) and math.isfinite(float(_y)):
                        self._add_h_marker(float(_y), quiet=True)
            watch_saved = data.get("watch_params") or data.get("watch_last")
            if watch_saved:
                self._saved_watch_params = [k for k in watch_saved if isinstance(k, str)]
            self.cl_ff_check.setChecked(bool(data.get("cl_ff_on", True)))
            if "cl_roll_on" in data:
                self.cl_roll_check.setChecked(bool(data["cl_roll_on"]))
            if "cl_pitch_on" in data:
                self.cl_pitch_check.setChecked(bool(data["cl_pitch_on"]))
            ce = data.get("cable_enable")
            if isinstance(ce, dict):
                for m, cb in self.cable_enable_checks.items():
                    v = ce.get(str(m))
                    if isinstance(v, bool):
                        cb.blockSignals(True)
                        cb.setChecked(v)
                        cb.blockSignals(False)
                self._refresh_motor_rows()
            saved_raw = data.get("angle_baseline_raw", {})
            for j in WRIST_ENCODERS:
                rv = saved_raw.get(str(j))
                if isinstance(rv, int) and 0 <= rv <= 0xFFFF:
                    self._angle_baseline_raw[j] = rv
                    self.angle_baseline[j] = self._axis_deg(j, rv)
            # 窗口几何不恢复：每次启动固定 1600x900 居中（16:9）。
        except Exception as exc:
            print(f"[layout] 布局加载部分失败: {exc!r}")

    def _save_layout(self) -> None:
        import os

        if os.environ.get("QT_QPA_PLATFORM") == "offscreen":
            return  # 离屏测试实例不写布局，防止污染用户配置
        hybrid_profiles = [dict(profile) for profile in self._hybrid_tension_profiles]
        hybrid_profiles[self._hybrid_return_index] = self._hybrid_tension_fields()
        legacy_hybrid = {key: edit.text() for key, edit in self._c1_position_edits.items()}
        legacy_hybrid.update(hybrid_profiles[0])
        data = {
            "checked": [
                k for k, ch in self.channels.items() if ch.tree_item.checkState(0) == Qt.Checked
            ],
            "colors": {k: ch.color for k, ch in self.channels.items() if ch.color not in PALETTE},
            "window": self.window_combo.currentText(),
            "yauto": self.yauto_check.isChecked(),
            "normalize": self.norm_check.isChecked(),
            "abstime": self.abstime_check.isChecked(),
            "only_online": self.only_online_check.isChecked(),
            "ramp": self.ramp_check.isChecked(),
            "safety_on": True,
            "ramp_rate": self.ramp_rate_spin.value(),
            "step": self.step_combo.currentText(),
            "cl_params": {k: e.text() for k, e in self.cl_edits.items()},
            "coordinated_lead": self.cl_lead_check.isChecked(),
            "c1_position_params": legacy_hybrid,
            "hybrid_return_cable": self._hybrid_return_index,
            "hybrid_tension_profiles": hybrid_profiles,
            "hybrid_angle_pi": [[edit.text() for edit in row] for row in self._hybrid_pi_edits],
            "hybrid_ff_axes": [check.isChecked() for check in self._hybrid_ff_checks],
            "hybrid_solve_limit": self.cl_solve_check.isChecked(),
            "pos_loop": 2,
            "cl_model_on": False,
            "cl_mode": self._cl_mode,
            "tension_guard": dict(self._tension_guard_saved),
            "tension_link_version": 2,
            "tension_link": dict(self._tension_link_saved),
            "tension_estimate_k_n_mm": list(self._tension_estimate_k),
            "tension_trend": self._tension_trend_on,
            "tension_len_folded": self._tension_len_folded,
            "tension_ch_map": list(self._tension_ch_map),
            "theme": AT.current_name(),
            "custom_theme": getattr(self, "_custom_theme", None),
            "angle_baseline_raw": {str(j): self._angle_baseline_raw[j] for j in WRIST_ENCODERS},
            "ylimits": [self.ymin_spin.value(), self.ymax_spin.value()],
            "plot_hz": int(getattr(self, "_plot_hz", PLOT_HZ)),
            "plot_aa": self.aa_check.isChecked(),
            # 双击加的横线标记（数值，按添加顺序；重启后恢复到原位）
            "h_markers": [
                round(float(m.value()), 3)
                for m in getattr(self, "_h_markers", ())
                if math.isfinite(float(m.value()))
            ],
            "cl_roll_on": self.cl_roll_check.isChecked(),
            "cl_sign_version": 2,
            "legacy_roll_tau_sign": getattr(self, "_legacy_roll_tau_sign", None),
            "cl_ff_on": self.cl_ff_check.isChecked(),
            "cl_pitch_on": self.cl_pitch_check.isChecked(),
            # 逐绳使能开关（缺省=全勾选；旧布局无此键按全勾处理）
            "cable_enable": {str(m): cb.isChecked() for m, cb in self.cable_enable_checks.items()},
            "direct_sign": {str(k): float(v) for k, v in self._direct_sign.items()},
            "watch_params": (
                [k for k, _ in self.watch_window.tiles]
                if self.watch_window is not None and self.watch_window.isVisible()
                else None
            ),
            "watch_last": ([k for k, _ in self.watch_window.tiles] if self.watch_window else None),
            # geometry 不存：窗口几何从不恢复（固定 1600x900 居中），存了就是死数据。
        }
        try:
            exports.save_layout_json(data)
        except Exception:
            pass

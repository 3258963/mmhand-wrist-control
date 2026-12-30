"""子窗口切换、主题和实时状态。"""

from __future__ import annotations

import json
import math
import time

import numpy as np
import pyqtgraph as pg
from PySide6.QtGui import QColor
from PySide6.QtWidgets import QApplication, QDialog

import wrist.ui.theme as AT
from wrist.channels import ENCODER_MASK, WRIST_ENCODERS
from wrist.settings import SERVO_TARGETS, TELEMETRY_PATH
from wrist.ui.diagnostics import ParameterWatchWindow, ServoInfoWindow
from wrist.ui.dialogs import CustomThemeDialog
from wrist.ui.plot import BUFFER_SECONDS, PLOT_GL_OK
from wrist.ui.status import CHC, STATE_NAMES
from wrist.ui.tension import RTensionWindow


class DisplayMixin:
    def _toggle_servo_info_window(self) -> None:
        """打开/关闭舵机信息窗。"""
        win = getattr(self, "servo_info_window", None)
        if win is not None and win.isVisible():
            win.close()
            return
        self.servo_info_window = ServoInfoWindow(self)
        self.servo_info_window.show()
        self.servo_info_window.request_range()  # 顺手请求一次逻辑行程

    def _toggle_watch_window(self) -> None:
        if self.watch_window is not None and self.watch_window.isVisible():
            # 收口到 closeEvent：停表/清引用/销毁都在那里做（X 关闭同一条路）
            self.watch_window.close()
            return
        self.watch_window = ParameterWatchWindow(self)
        saved = getattr(self, "_saved_watch_params", None)
        if saved:
            for k in saved:
                self.watch_window.add_param(k)
        else:
            for k in (
                "roll_cur",
                "roll_tgt",
                "roll_err",
                "pitch_cur",
                "pitch_tgt",
                "pitch_err",
                "m27_off",
                "m28_off",
                "m29_off",
            ):
                self.watch_window.add_param(k)
        self.watch_window.show()
        self._apply_run_prio()  # 闭环运行中打开 → 直接按当前档位起（勾了运行优先就是 30Hz）

    def _on_theme_selected(self, index: int) -> None:
        names = list(AT.DISPLAY_NAMES)
        name = names[index] if 0 <= index < len(names) else "night"
        if name == "custom":
            dlg = CustomThemeDialog(self, getattr(self, "_custom_theme", None))
            if dlg.exec() != QDialog.DialogCode.Accepted:
                self._sync_theme_combo()  # 取消：下拉回退到当前生效主题
                return
            self._custom_theme = dlg.overrides
            AT.set_theme("custom", self._custom_theme)
        else:
            AT.set_theme(name)
        self._apply_theme()
        self._save_layout()

    def _sync_theme_combo(self) -> None:
        names = list(AT.DISPLAY_NAMES)
        idx = names.index(AT.current_name()) if AT.current_name() in names else 0
        self.theme_combo.blockSignals(True)
        self.theme_combo.setCurrentIndex(idx)
        self.theme_combo.blockSignals(False)

    def _style_legend(self) -> None:
        """图例：半透明底 + 小字号。

        原来图例是默认的"实底框"，压在曲线区左上角整块挡住波形；改成主题色
        半透明底（约 70% 不透明）+ 8pt 字，既认得出、又不挡数据。
        """
        lg = getattr(self, "legend", None)
        if lg is None:
            return
        try:
            bg = pg.mkColor(AT.T("panel"))
            bg.setAlpha(180)
            lg.setBrush(pg.mkBrush(bg))
            line = pg.mkColor(AT.T("panel_line"))
            line.setAlpha(140)
            lg.setPen(pg.mkPen(line))
            lg.setLabelTextSize("8pt")
        except Exception:  # 老版本 pyqtgraph 没有这些方法时保持默认
            pass

    def _apply_theme(self) -> None:
        """全局 QSS + 曲线区背景/轴色 + 曲线色板互换 + 观测台样式即时重建；
        动态着色路径读 AT.T 自动跟随。曲线色仅互换默认色板内的，用户自定不动。"""
        app = QApplication.instance()
        if app is not None:
            style = AT.build_app_qss()
            if app.styleSheet() != style:
                app.setStyleSheet(style)
        pg.setConfigOptions(background=AT.T("plot_bg"), foreground=AT.T("plot_fg"))
        if getattr(self, "plot", None) is not None:
            self.plot.setBackground(AT.T("plot_bg"))
            fg_pen = pg.mkPen(AT.T("plot_fg"))
            for name in ("left", "bottom"):
                ax = self.plot.getAxis(name)
                ax.setPen(fg_pen)
                ax.setTextPen(fg_pen)
            self._style_legend()  # 图例底色跟主题走
        if AT.curve_palette() is AT.CURVE_LIGHT:
            swap = dict(zip(AT.CURVE_DARK, AT.CURVE_LIGHT))
        else:
            swap = dict(zip(AT.CURVE_LIGHT, AT.CURVE_DARK))
        for ch in self.channels.values():
            if ch.color in swap:
                ch.color = swap[ch.color]
        if self.rt_window is not None:
            self.rt_window.setStyleSheet(AT.build_dashboard_qss())
            # 走势线颜色随主题重设（Sparkline 构造时定色，切主题后需更新）
            for i, card in enumerate(getattr(self.rt_window, "cards", ())):
                card.spark._color = CHC(i)
                card.spark.update()
        # 拒绝弹窗样式是构造时烘焙的，切主题要跟着刷
        dlg = getattr(self, "_reject_dlg", None)
        if dlg is not None:
            dlg._apply_theme()

    def _toggle_rt_window(self) -> None:
        if self.rt_window is not None and self.rt_window.isVisible():
            # 收口到 closeEvent：停表/清引用/销毁都在那里做（X 关闭同一条路）
            self.rt_window.close()
            return
        self.rt_window = RTensionWindow(self)
        self.rt_window.show()
        if self._tension_sensor is not None and hasattr(self._tension_sensor, "received_at"):
            self._tension_status_refresh()
        self._apply_run_prio()  # 闭环运行中打开 → 直接按当前档位起（勾了运行优先就是 30Hz）

    def _update_tables(self) -> None:
        if self.isMinimized():
            return
        self._table_frames = getattr(self, "_table_frames", 0) + 1
        enc_online = self.status_info.get("encoder_online", 0)
        grey = QColor(AT.T("muted"))
        white = QColor(AT.T("text"))
        good = QColor(AT.T("good"))
        bad = QColor(AT.T("bad"))
        # 差分刷新：只有文本/颜色真的变了才碰 item，避免每拍触发整表重绘。
        cache = getattr(self, "_enc_cell_cache", None)
        if cache is None:
            cache = self._enc_cell_cache = {}
        for row, j in enumerate(WRIST_ENCODERS):
            online = bool(enc_online >> j & 1)
            raw = self.channels[f"enc_raw_{j}"].buf.last()
            raw_txt = "-" if math.isnan(raw) else f"{raw:.0f}"
            if cache.get((j, 1)) != raw_txt:
                cache[(j, 1)] = raw_txt
                self.enc_table.item(row, 1).setText(raw_txt)
            disp_raw = self._enc_filt_raw.get(j)
            if disp_raw is None:
                disp_raw = raw
            deg_txt = "-" if math.isnan(raw) else f"{self._axis_deg(j, disp_raw):+.2f}"
            if cache.get((j, 2)) != deg_txt:
                cache[(j, 2)] = deg_txt
                self.enc_table.item(row, 2).setText(deg_txt)
            if cache.get((j, 3)) != online:
                cache[(j, 3)] = online
                self.enc_table.item(row, 3).setText("● 在线" if online else "○ 离线")
                self.enc_table.item(row, 3).setForeground(good if online else bad)
            if cache.get((j, "fg")) != online:
                cache[(j, "fg")] = online
                fg = white if online else grey
                for c in range(4):
                    self.enc_table.item(row, c).setForeground(fg)
        self._refresh_table_visibility()

    def _refresh_table_visibility(self) -> None:
        if not hasattr(self, "enc_table"):
            return
        enc_online = self.status_info.get("encoder_online", 0)
        only_online = (
            self.only_online_check.isChecked() if hasattr(self, "only_online_check") else True
        )
        hide_cache = getattr(self, "_rowhide_cache", None)
        if hide_cache is None:
            hide_cache = self._rowhide_cache = {}
        for row, j in enumerate(WRIST_ENCODERS):
            hide = only_online and not (enc_online >> j & 1)
            if hide_cache.get(j) != hide:
                hide_cache[j] = hide
                self.enc_table.setRowHidden(row, hide)
        for m in SERVO_TARGETS:
            self._update_motor_info(m)

        if hasattr(self, "cl_roll_now") and hasattr(self, "cl_pitch_now"):
            live = getattr(self.rx_thread, "feedback", None)
            fb = self._capture_feedback() if live is not None else None
            pose = self._wrist_pose_now(fb)
            if self._cl_mode == "c1_position":
                try:
                    r_tgt, p_tgt = self._c1_position_targets(pose or (0.0, 0.0))
                except ValueError:
                    r_tgt = p_tgt = math.nan
            else:
                r_tgt = self._cl_fval("roll_tgt", 0.0, -999.0, 999.0)
                p_tgt = self._cl_fval("pitch_tgt", 0.0, -999.0, 999.0)
            _cmd = getattr(self, "_c1_cmd_tgt", None)
            if self._cl_mode == "c1_position" and self.cl_enabled and _cmd is not None:
                r_tgt, p_tgt = _cmd[0], _cmd[1]
            command = self._pose_command if self.cl_enabled else None
            if command is not None:
                _, r_tgt, p_tgt, _ = command
            if pose is not None:
                self.cl_roll_now.setText(f"ROLL  {pose[0]:+6.2f}°→{r_tgt:+6.2f}°")
                self.cl_pitch_now.setText(f"PITCH {pose[1]:+6.2f}°→{p_tgt:+6.2f}°")
            # 实测曲线使用同一帧的磁编时间。闭环目标使用控制拍时间，GUI 不重复造样本。
            rel = self._latest_t
            if fb is not None and self.t0 is not None:
                rel = min(x[0] for x in fb.encoder) - self.t0
            if pose is not None and rel is not None and math.isfinite(rel):

                def append_new(name, stamp, value):
                    buf = self.channels[name].buf
                    if buf.last_sample() != (stamp, value):
                        buf.append(stamp, value)

                append_new("pose_roll", rel, pose[0])
                append_new("pose_pitch", rel, pose[1])
                target_at = command[0] - self.t0 if command and self.t0 is not None else rel
                append_new("pose_roll_tgt", target_at, r_tgt)
                append_new("pose_pitch_tgt", target_at, p_tgt)
                if self._cl_mode == "c1_position" and self.cl_enabled and _cmd is not None:
                    force = command[3] if command else _cmd[2]
                    if math.isfinite(force):
                        append_new(
                            f"tension_f{self._hybrid_return_index + 1}_tgt", target_at, force
                        )
        roll_raw = self._enc_filt_raw[16]
        pitch_raw = self._enc_filt_raw[17]
        for axis, j, big, detail in (
            ("ROLL", 16, self.roll_label, self.roll_detail),
            ("PITCH", 17, self.pitch_label, self.pitch_detail),
        ):
            raw = roll_raw if j == 16 else pitch_raw
            base = self.angle_baseline[j]
            if raw is None or math.isnan(raw):
                big.setText(f"{axis}   --.-°")
                detail.setText("无数据（编码器离线？）")
                continue
            cur = self._axis_deg(j, raw)
            if base is None:
                big.setText(f"{axis}   {cur:+7.2f}°")
                detail.setText(f"绝对角  raw {raw:.0f}  （未设基准，主显示为绝对角）")
            else:
                big.setText(f"{axis}   {self._angle_delta(cur, base):+7.2f}°")
                detail.setText(f"绝对 {cur:+.2f}°  raw {raw:.0f}  基准 {base:+.2f}°")
        servo_online = self.status_info.get("servo_online", 0)
        # ABS 最小/最大要扫整个 120s 缓冲（12000 点 × 3 台），60Hz 每拍都扫一次
        # 实测占 _update_tables 的大头（0.93ms/拍）。改成 ~4Hz 重算 + 其余拍复用缓存：
        # 这两列本来就是"窗口内的极值"，4Hz 刷新肉眼无差别。
        self._servo_mm_count = getattr(self, "_servo_mm_count", 0) + 1
        mm_cache = getattr(self, "_servo_mm_cache", None)
        if mm_cache is None:
            mm_cache = self._servo_mm_cache = {}
        refresh_mm = (self._servo_mm_count % 15 == 1) or not mm_cache
        for r, m in enumerate(SERVO_TARGETS):
            buf = self.channels[f"m{m}_abs"].buf
            if refresh_mm:
                _, hist = buf.series(BUFFER_SECONDS)
                mm_cache[m] = (
                    float(np.nanmin(hist)) if hist.size else math.nan,
                    float(np.nanmax(hist)) if hist.size else math.nan,
                )
            mm_lo, mm_hi = mm_cache.get(m, (math.nan, math.nan))
            vals = [
                buf.last(),
                mm_lo,
                mm_hi,
                self.channels[f"m{m}_raw"].buf.last(),
                self.channels[f"m{m}_speed"].buf.last(),
                self.channels[f"m{m}_load"].buf.last(),
                self.channels[f"m{m}_current"].buf.last(),
                self.channels[f"m{m}_volt"].buf.last(),
                self.channels[f"m{m}_temp"].buf.last(),
            ]
            texts = ["-" if math.isnan(v) else f"{v:.2f}" for v in vals]
            texts.append("● 在线" if servo_online >> m & 1 else "○ 离线")
            for c, text in enumerate(texts, 1):
                cell = self.servo_table.item(r, c)
                if cell.text() != text:
                    cell.setText(text)

    def _update_status(self) -> None:
        live = getattr(self.rx_thread, "feedback", None)
        # 使用独立的 1 秒定时器。主窗最小化、仅打开张力口时仍显示链路状态。
        sensor = self._tension_sensor
        stats = getattr(sensor, "link_stats", dict)()
        if (
            sensor is not None
            and self.tension_status is not None
            and hasattr(sensor, "received_at")
        ):
            self._tension_status_refresh(stats)
        if self.connected and live is not None:
            r = self._link_rates = live.report()
            r.update(stats)
            r.update(
                plot_changes=self._plot_changes,
                first_plot_change_s=self._plot_change_s,
                plot_lines=sum(ch.curve is not None for ch in self.channels.values()),
                plot_paused=int(self.plot_frozen),
                plot_hz=round(getattr(self, "_plot_frames", 0) / max(0.001, r["span_s"]), 1),
            )
            self._plot_changes = 0
            self._plot_change_s = None
            age = (
                f"{r['ctrl_abs_max_ms']:.1f} ms"
                if r["control_hz"] and r["abs_age_ms"] is not None
                else "—"
            )
            self.rate_label.setText(
                f"ABS {r['abs_hz']:.0f} 帧/s · {r['abs_batch_hz']:.0f} 批/s  |  "
                f"计算 {r['control_hz']:.0f} Hz · 新位置 {r['used_abs_hz']:.0f} Hz  |  "
                f"运动写出 {r['motion_tx_hz']:.0f} Hz  |  位置最旧 {age}"
                f"  |  图 {r['plot_hz']:.0f} fps"
            )
            self.rate_label.setToolTip(
                f"统计窗口 {r['span_s']:.2f} s，刷新率按实际经过时间计算\n"
                f"主图 {r['plot_lines']} 条曲线，勾选变动 {r['plot_changes']} 次，"
                f"绘制均时 {getattr(self.plot, 'paint_ema_ms', 0.0):.1f} ms\n"
                f"控制采纳新磁编 {r['used_enc_hz']:.1f} Hz，新张力 {r['used_tension_hz']:.1f} Hz\n"
                f"磁编 {r['enc_hz']:.1f} Hz，ABS 最长批间隔 {r['abs_gap_max_ms']} ms\n"
                f"串口读 / 写最长 {r['read_max_ms']} / {r['write_max_ms']} ms，"
                f"运动指令最长排队 {r['tx_wait_max_ms']} ms\n"
                f"绘图队列峰值 {r['rx_q_max']}，ABS 到界面最长 {r['gui_abs_max_ms']} ms\n"
                "新位置按控制拍采用的新 ABS 帧计数。运动写出只计成功写入串口的闭环运动帧。"
            )
            self._safety("LINK_RATE", **r)
        self._plot_fps_last = getattr(self, "_plot_frames", 0)
        self._plot_frames = 0  # FPS 计数每秒归零（状态栏显示上一秒值）
        if self.t0 is not None:
            cutoff = (time.perf_counter() - self.t0) - 2.0
            for dq in self.rate_counters.values():
                while dq and dq[0] < cutoff:
                    dq.popleft()
        if self.connected and live is None and self.t0 is not None:
            names = {
                "enc_raw": "磁编raw",
                "enc_mapped": "映射",
                "servo_abs": "ABS",
                "servo_raw": "单圈",
                "servo_telem": "遥测",
            }
            # 🖥fps + paint 用时 + 每像素点数：帧率掉没掉、还差多少预算，一眼可见
            paint_ms = getattr(getattr(self, "plot", None), "paint_ema_ms", 0.0)
            self.rate_label.setText(
                " | ".join(
                    f"{names[k]} {len(dq) / 2.0:.0f}Hz" for k, dq in self.rate_counters.items()
                )
                + f" | 🖥{getattr(self, '_plot_fps_last', 0)}fps"
                + f"/{paint_ms:4.1f}ms"
                + f"/{getattr(self, '_pts_per_px', 2.0):.2f}px"
                + ("·GL" if PLOT_GL_OK else "·软")
            )
        state = self.status_info.get("state")
        state_txt = STATE_NAMES.get(state, str(state)) if state is not None else "-"
        mode_txt = " [直控]" if self.status_info.get("control_mode") == 1 else ""
        enc_on = (self.status_info.get("encoder_online", 0) & ENCODER_MASK).bit_count()
        srv_on = sum(1 for m in SERVO_TARGETS if self.status_info.get("servo_online", 0) >> m & 1)
        can = self.status_info.get("can_online", 0)
        conn = f"{self.port_combo.currentText().strip()} " if self.connected else ""
        shield = "⛔ 保护锁定 | " if self._lease_blocked else ""
        self.status_label.setText(
            f"{shield}{conn}状态 {state_txt}{mode_txt} | CAN {'在线' if can else '离线'} | "
            f"磁编在线 {enc_on}/2 | M27-29 在线 {srv_on}/3"
        )
        if TELEMETRY_PATH:
            self._tele_emit()

    def _timed_slot(self, key: str, fn):
        """返回定时器槽：开遥测时包一层计时，否则原样返回（零额外开销）。"""
        if not TELEMETRY_PATH:
            return fn
        return lambda: self._timed(key, fn)

    def _timed(self, key: str, fn) -> None:
        """包一层计时：记录上一秒内该回调的最大耗时（用于定位是谁卡住循环）。"""
        if not TELEMETRY_PATH:
            fn()
            return
        t0 = time.perf_counter()
        try:
            fn()
        finally:
            dt = (time.perf_counter() - t0) * 1000.0
            if dt > self._tele_max.get(key, 0.0):
                self._tele_max[key] = dt

    def _tele_beat(self) -> None:
        """50ms 心跳：记录事件循环的迟到量（被长回调阻塞会直接反映在这）。"""
        now = time.perf_counter()
        last = self._tele_last
        self._tele_last = now
        if last is not None:
            late = (now - last) * 1000.0 - 50.0  # 减掉心跳自身间隔才是"被占用"
            if late > self._tele_gap_ms:
                self._tele_gap_ms = late

    def _tele_emit(self) -> None:
        """把上一秒的运行指标追加成一行 JSONL。写失败不影响主流程。"""
        gap, self._tele_gap_ms = self._tele_gap_ms, 0.0
        table_hz, self._table_frames = getattr(self, "_table_frames", 0), 0
        spans = dict(self._tele_max)
        self._tele_max = {}
        sensor = self._tension_sensor
        last = self._tension_last
        fps = int(getattr(self, "_plot_fps_last", 0))
        rec = {
            "t": round(time.time(), 3),
            "fps": fps,
            # 无数据时主图不重绘，paint_ema 是上次的陈旧值 → 记 None 免得骗人
            "paint_ms": (
                round(float(getattr(self.plot, "paint_ema_ms", 0.0)), 2) if fps > 0 else None
            ),
            "pts_px": round(float(getattr(self, "_pts_per_px", 0.0)), 2),
            "loop_late_ms": round(gap, 1),
            "drain_max_ms": round(spans.get("drain", 0.0), 2),
            "plot_max_ms": round(spans.get("plot", 0.0), 2),
            "table_max_ms": round(spans.get("table", 0.0), 2),
            "tension_max_ms": round(spans.get("tension", 0.0), 2),
            "table_hz": int(table_hz),
            "rx_q": int(self.rx_queue.qsize()),
            "enc_hz": int(len(self.rate_counters["enc_raw"]) / 2),
            "telem_hz": int(len(self.rate_counters["servo_telem"]) / 2),
            "tension_age_ms": (
                None if last is None else round((time.perf_counter() - last[0]) * 1000.0, 1)
            ),
            "tension_err": (None if sensor is None else int(sensor.protocol_errors)),
            "armed": bool(self.armed),
            "cl": bool(self.cl_enabled),
            "mode": self._cl_mode,
            "plot_ms": int(self.plot_timer.interval()),
            "table_ms": int(self.table_timer.interval()),
            "link": self._link_rates,
        }
        try:
            with open(TELEMETRY_PATH, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
        except OSError:
            pass

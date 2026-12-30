"""直控、闭环实验和逐拍诊断的记录。"""

from __future__ import annotations

import io
import math
import os
import time
from datetime import datetime

import wrist.paths as paths
import wrist.recording.experiment as wrist_experiment
import wrist.recording.export as exports
import wrist.recording.safety as safety
import wrist.recording.trace as force_trace
import wrist.settings as settings
from wrist.channels import MOTOR_FOR_CABLE, WRIST_ENCODERS
from wrist.control.feedforward import tracking_errors
from wrist.control.position import MODEL_AXIS_SIGN
from wrist.settings import CL_LOOP_PERIOD_S, SERVO_TARGETS, TENSION_N_PER_RAW


class CaptureMixin:
    def _record_direct_row(self) -> None:
        """兼容旧版 50 Hz 对照表。延迟到达的定时回调不能重开上一轮文件。"""
        if not self.cl_enabled or self._cl_stop_request is not None:
            return
        fp = getattr(self, "_direct_log_fp", None)
        if fp is None:
            return
        try:
            if getattr(self, "_direct_t0", None) is None:
                self._direct_t0 = time.perf_counter()
            t = time.perf_counter() - self._direct_t0
            cells = [f"{t:.4f}"]
            for m in SERVO_TARGETS:

                def last(key, mm=m):
                    ch = self.channels.get(f"m{mm}_{key}")
                    v = ch.buf.last() if ch is not None else math.nan
                    return "" if v is None or not math.isfinite(v) else f"{v:.0f}"

                tgt = self.targets.get(m)
                cells += [
                    last("abs"),
                    last("raw"),
                    last("speed"),
                    last("load"),
                    "" if tgt is None else str(int(tgt)),
                ]
            fp.write(",".join(cells) + "\n")
            self._direct_log_n = getattr(self, "_direct_log_n", 0) + 1
            if self._direct_log_n % 20 == 0:
                fp.flush()
        except (OSError, TypeError, ValueError):
            self._direct_log_close()

    def _direct_log_open(self) -> None:
        """仅在闭环启动成功后按需创建旧格式文件。"""
        self._direct_log_close()
        if not settings.DIRECT_LOG_ON or not self.cl_enabled or self._cl_stop_request is not None:
            return
        try:
            d = paths.ROOT / "run_data" / "direct"
            d.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            path = d / f"direct_{stamp}.csv"
            n = 2
            while path.exists():
                path = d / f"direct_{stamp}_{n}.csv"
                n += 1
            fp = io.open(path, "w", encoding="utf-8", newline="")
            fp.write(f"# 直控录制 {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            fp.write("# t_s 从本文件首次记录起算（perf_counter，微秒级分辨率）\n")
            fp.write(
                "# abs=多圈位置[counts] raw=单圈 speed=舵机自报速度[c/s] "
                "load=负载 tgt=本帧下发的目标[counts]\n"
            )
            header = ["t_s"]
            for m in SERVO_TARGETS:
                header += [f"M{m}_abs", f"M{m}_raw", f"M{m}_speed", f"M{m}_load", f"M{m}_tgt"]
            fp.write(",".join(header) + "\n")
            self._direct_log_fp = fp
            self._direct_log_path = str(path)
            self._direct_log_n = 0
            self._direct_t0 = None
        except OSError:
            self._direct_log_fp = None

    def _direct_log_close(self) -> None:
        fp = getattr(self, "_direct_log_fp", None)
        if fp is not None:
            try:
                fp.close()
            except OSError:
                pass
            n = getattr(self, "_direct_log_n", 0)
            name = os.path.basename(getattr(self, "_direct_log_path", "") or "")
            if n:
                self._ctrl_status(f"⏺ 直控数据已存（{n} 行）: {name}", log=False)
        self._direct_log_fp = None

    def _safety(self, action: str, **fields) -> None:
        """写一行安全取证日志（连上设备时才写；测试/离线不产生垃圾）。"""
        if not self.connected:
            return
        info = {"mode": self._cl_mode, "armed": int(self.armed), "cl": int(self.cl_enabled)}
        last = self._tension_last
        if last is not None:
            info["f"] = "/".join(f"{v:.2f}" for v in last[1])
            info["age_ms"] = int((time.perf_counter() - last[0]) * 1000)
        else:
            info["f"] = "-"
        info.update(fields)
        experiment = self._experiment
        if experiment is not None and action not in ("CL_START", "CL_STOP"):
            experiment.event(action, info)
        safety.safety_log(action, **info)

    def _experiment_settings(self):
        """仅 GUI 线程。保存输入框原文和开关，空白表示沿用控制器默认值。"""
        settings = {
            k: v
            for k, v in self._cl_snap.items()
            if k not in ("__position", "__hybrid", "__c1", "__guards", "__limits")
        }
        settings.update(
            __c1=dict(self._cl_snap["__c1"]),
            __guards=dict(self._cl_snap["__guards"]),
            hybrid_return_cable=self._hybrid_return_index + 1,
            hybrid_pi=[[w.text() for w in row] for row in self._hybrid_pi_edits],
            hybrid_ff_axes=[w.isChecked() for w in self._hybrid_ff_checks],
            hybrid_solve_limit=self.cl_solve_check.isChecked(),
            impedance_auto=getattr(self, "_imp_auto_on", False),
            sweep=dict(
                enabled=self.sweep_check.isChecked(),
                axis=self.sweep_axis.currentText(),
                hz=self.sweep_freq.value(),
                amplitude=self.sweep_amp.value(),
                pitch_amplitude=self.sweep_amp_p.value(),
                center_zero=self.sweep_center0.isChecked(),
            ),
            tension_channels=list(self._tension_ch_map),
        )
        return settings

    def _experiment_notice(self, message):
        # 延迟的保存提示只写消息区，不能覆盖刚发生的故障状态。
        self.ctrl_log.appendPlainText(f"[{time.strftime('%H:%M:%S')}] {message}")
        if message.startswith("⚠"):
            safety.safety_log("RECORD_WARNING", message=message)

    def _start_experiment(self, initial):
        if (
            not settings.EXPERIMENT_LOG_ON
            or not self.cl_enabled
            or self._cl_stop_request is not None
        ):
            return
        try:
            self._experiment_writers = [t for t in self._experiment_writers if t.is_alive()]
            self._experiment_config = self._experiment_settings()
            calib = self.wrist_calib
            limits = self._effective_flimits()[:2]
            if self._cl_mode == "c1_position" and self._c1_position_params is not None:
                return_params = self._c1_position_params.c1
                limits = (return_params.min_n, return_params.max_n)
            parameters = dict(
                settings=self._experiment_config,
                control_period_s=CL_LOOP_PERIOD_S,
                motors=sorted(self._cl_motor_on),
                motor_for_cable=MOTOR_FOR_CABLE,
                motor_origin=dict(self._motor_origin),
                start_abs=[v for _, v in initial.motor],
                start_tension_error=initial.tension_error(),
                angle_baseline_deg=dict(self.angle_baseline),
                tension_N_per_raw=TENSION_N_PER_RAW,
                tension_link=dict(self._tension_link_saved),
                force_limits_N=limits,
                stop_limit_N=self._force_fmax(),
                calibration=None
                if calib is None
                else dict(
                    k_counts_per_m=list(calib.k_counts_per_m),
                    zero_offset_deg=list(calib.zero_offset_deg),
                ),
            )
            recording = wrist_experiment.Experiment(
                self._cl_mode, parameters, lambda msg: self._ui_call(self._experiment_notice, msg)
            )
            self._experiment_writers.append(recording.thread)
            self._experiment = recording
            if hasattr(self.rx_thread, "experiment"):
                self.rx_thread.experiment = recording
        except Exception as exc:
            self._experiment_notice(f"⚠ 无法启动自动记录：{exc}")

    def _finish_experiment(self, reason):
        recording = self._experiment
        if recording is not None:
            self._experiment = None
            if getattr(self.rx_thread, "experiment", None) is recording:
                self.rx_thread.experiment = None
            recording.stop(reason)

    def _record_diag(self, mode_id: int, roll: float, pitch: float, fvals, tau, p) -> None:
        """自动记录逐拍。手动导出的张力、张紧仍按每五拍缓存。"""
        manual = mode_id == 3 or self._cl_tick_count % 5 == 0
        if not manual and self._experiment is None:
            return
        n = getattr(p, "null_dir", None)
        if n is None:  # 张力模式没有 null_dir → 用几何缓存里的 n̂
            geo = self._force_geo(roll, pitch)
            n = geo[1] if geo is not None else None
        t_m = sum(fvals[i] * n[i] for i in range(3)) if n else float("nan")
        pre = getattr(p, "t_target", None)
        if pre is None:
            pre = getattr(p, "preload_n", float("nan"))
        fb = self._tick.feedback
        t_rel = fb.now - self.t0
        ages = [
            (fb.now - stamp) * 1000
            for stamp in (
                fb.tension[0],
                min(v[0] for v in fb.encoder),
                min(v[0] for v in fb.motor),
                fb.status_at,
            )
        ]
        request = p.tau_d if mode_id == 3 else (math.nan, math.nan)
        allocated = self._allocated_tau if mode_id == 3 else (math.nan, math.nan)
        state = self._force_state if mode_id == 3 else self._tension_state
        row = (
            t_rel,
            float(mode_id),
            roll,
            pitch,
            fvals[0],
            fvals[1],
            fvals[2],
            t_m,
            (tau[0] if tau else float("nan")) * 1000.0,  # mN·m（保留 2 位小数）
            (tau[1] if tau else float("nan")) * 1000.0,
            float(pre),
            *self._force_trim,
            self._cl_dt * 1000,
            *ages,
            *(x * 1000 for x in request),
            *(x * 1000 for x in allocated),
            self._imp_alpha if mode_id == 3 else math.nan,
            *state.p_counts,
            *state.i_counts,
            *map(int, state.saturated),
            int(self._cl_mode == "impedance"),
            self._cl_fval("alpha_cap", 1.0, 0.05, 1.0) if mode_id == 3 else math.nan,
            *(tuple(map(int, self._torque_axes())) if mode_id == 3 else (0, 0)),
        )
        if mode_id == 3:
            imp = self._cl_mode == "impedance"
            rates = (
                self._imp_omega
                if imp
                else self._diag_rate.update(
                    *(self._axis_deg(j, x[1]) for j, x in zip(WRIST_ENCODERS, fb.encoder)),
                    min(x[0] for x in fb.encoder),
                )
            )
            r_ui = tuple(tuple(s * a for a in axis) for s, axis in zip(MODEL_AXIS_SIGN, p.r_m))
            errors = tracking_errors(r_ui, n, fvals, self._f_d_last)
            lead = getattr(self._tick, "lead", None)
            trace = force_trace.capture(
                self._tick,
                self.t0,
                self._cl_beat,
                targets=self.targets,
                angles=self._imp_targets if imp else (math.nan, math.nan),
                rates=rates,
                tension=self._f_d_last,
                preload=self._alloc_info["t"],
                errors=errors,
                beta=p.ff_gain,
                ff=state.ff_counts,
                pi=lead.pi if lead else self._tick.pi_request,
            )
            row += (trace,)
            self._tick.recorded = True
        self._tick.diag = row
        if manual:
            self._diag_rows.append(row)

    def _record_rejected_force_tick(self):
        """记录未生成控制量的拍次，不沿用上次目标和估计值。"""
        fb = self._tick.feedback
        if self.t0 is None:
            return
        row = [math.nan] * (1 + len(force_trace.BASE_HEADER))
        row[0:2] = [fb.now - self.t0, 3]
        if fb.tension and len(fb.tension[1]) == 3:
            row[4:7] = fb.tension[1]
        row[14] = self._cl_dt * 1000.0
        row[1 + force_trace.BASE_HEADER.index("impedance")] = int(self._cl_mode == "impedance")
        # 停环拍也保留该拍配置，用于定位是哪个算法触发保护。无效参数不能再次触发解析异常。
        values = self._lead_values() if self._in_gui_thread() else self._snapshot()
        try:
            self._tick.lead_model = self._parse_lead_model(values)
            beta = float(values.get("ff_len", "").strip() or 0)
        except (KeyError, ValueError):
            beta = math.nan
        row.append(
            force_trace.capture(
                self._tick,
                self.t0,
                self._cl_beat,
                stopped=self._cl_stop_request is not None,
                beta=beta,
            )
        )
        self._tick.diag = tuple(row)
        self._diag_rows.append(self._tick.diag)

    def _export_diag_csv(self) -> None:
        """导出诊断 CSV。

        位置模式：t_s, roll, pitch, tgt_roll, tgt_pitch, 下发目标 counts, 实测 counts（20 Hz）
        力矩和阻抗逐拍附加前馈、时序及限幅。张力和张紧保留 20 Hz。
        混合模式：三绳实测张力、电机位置、复位绳及两轴前馈状态。
        """
        if self._cl_mode == "c1_position":
            rows = list(self._c1_diag_rows)
            if len(rows) < 2:
                self._ctrl_status("诊断：先运行混合模式采集数据", log=False)
                return
            name = "diag_c1_position_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3] + ".csv"
            path = exports.dump_csv(
                name,
                header=list(wrist_experiment.HYBRID),
                t=[row[0] for row in rows],
                columns=[list(col) for col in zip(*(row[1:] for row in rows))],
            )
            self._ctrl_status(
                f"诊断：已导出 {len(rows)} 行 → {name}" if path else "诊断：导出失败", log=False
            )
            return
        if self._cl_mode == "position":
            rows = list(self._pos_diag_rows)
            if len(rows) < 2:
                self._ctrl_status("诊断：位置模式还没有数据（先跑一次闭环 ≥1 秒）", log=False)
                return
            name = "diag_pos_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3] + ".csv"
            cols = list(zip(*[r[1:] for r in rows]))
            path = exports.dump_csv(
                name,
                header=list(wrist_experiment.POSITION),
                t=[r[0] for r in rows],
                columns=[list(c) for c in cols],
            )
            self._ctrl_status(
                (
                    f"诊断：已导出 {len(rows)} 行 → {name}"
                    if path
                    else "诊断：导出失败（路径校验不过）"
                ),
                log=False,
            )
            return
        rows = list(self._diag_rows)
        if not rows or (len(rows) < 2 and not isinstance(rows[0][-1], force_trace.Trace)):
            self._ctrl_status("诊断：还没有数据（先跑一次闭环 ≥1 秒）", log=False)
            return
        name = "diag_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3] + ".csv"
        extended = isinstance(rows[0][-1], force_trace.Trace)
        header = force_trace.BASE_HEADER + (force_trace.EXTRA_HEADER if extended else ())
        cols = zip(*(r[1:-1] + r[-1].export() if extended else r[1:] for r in rows))
        path = exports.dump_csv(
            name,
            header=list(header),
            t=[r[0] for r in rows],
            columns=list(cols),
            value_precision=6 if extended else 2,
        )
        self._ctrl_status(
            (f"诊断：已导出 {len(rows)} 行 → {name}" if path else "诊断：导出失败（路径校验不过）"),
            log=False,
        )

    SINE_LOG_DIR = "sine"

    def _sine_test_selected(self):
        if self._cl_mode == "tension":
            return self.cl_tension_sine_check.isChecked() or self.cl_auto_tune_check.isChecked()
        if self._cl_mode == "c1_position":
            return self.cl_c1_sine_check.isChecked() or self.cl_c1_auto_check.isChecked()
        return False

    def _sine_log_open(self) -> None:
        """停环时预选测试只改设置，不能提前建空表。"""
        if (
            not self.cl_enabled
            or self._cl_stop_request is not None
            or not self._sine_test_selected()
        ):
            return
        self._sine_log_close()
        try:
            d = str(paths.ROOT / "run_data" / self.SINE_LOG_DIR)
            os.makedirs(d, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            path = os.path.join(d, f"sine_{stamp}.csv")
            # 同一秒内连开两次（同一轮里勾选→起环）不能覆盖前一个文件
            _n = 2
            while os.path.exists(path):
                path = os.path.join(d, f"sine_{stamp}_{_n}.csv")
                _n += 1
            fp = io.open(path, "w", encoding="utf-8", newline="")
            amp = self._cl_fval("sine_amp", 1.0, 0.0, 100.0)
            hz = self._cl_fval("sine_hz", 0.5, 0.0, 20.0)
            ph = self._cl_fval("sine_phase", 0.0, -360.0, 360.0)
            sg = (
                self.cl_edits["sine_sign"].text()
                if self.cl_edits.get("sine_sign") is not None
                else "1,1,1"
            )
            base = [self._cl_fval(f"f{i}_tgt", 2.0, 0.0, 50.0) for i in (1, 2, 3)]

            def _raw(k):
                try:
                    return self.cl_edits[k].text().strip() or "-"
                except (KeyError, AttributeError):
                    return "?"

            # 混合行（`_c1_position_edits`）的原文读取器：下面「混合正弦」与
            # 「混合模式增益」两段都用它，只定义一次。
            def _rawc(k, d="-"):
                try:
                    return self._c1_position_edits[k].text().strip() or d
                except (KeyError, AttributeError):
                    return "?"

            fp.write(f"# 正弦跟随测试 {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            if self._cl_mode == "c1_position":
                label = f"C{self._hybrid_return_index + 1}"

                # 目标角框留空时，运行时基值取的是实测角度 —— 文件头据此写。
                def _ang_base(k):
                    try:
                        return self._c1_position_edits[k].text().strip() or "实测"
                    except (KeyError, AttributeError):
                        return "?"

                fp.write(
                    f"# 混合正弦 复位绳={label} {label}幅度={_rawc('c1_sine_amp', '3')}N "
                    f"{label}频率={_rawc('c1_sine_hz', '0.25')}Hz "
                    f"{label}相位={_rawc('c1_sine_phase', '0')}deg "
                    f"{label}符号={_rawc('c1_sine_sign', '1')} "
                    f"基值={_rawc('c1_pos_target', '5')}N | "
                    f"角度频率={_rawc('ang_sine_hz', '0.2')}Hz "
                    f"ROLL幅值={_rawc('ang_sine_roll', '0')}deg "
                    f"PITCH幅值={_rawc('ang_sine_pitch', '0')}deg "
                    f"角度基值=({_ang_base('roll_tgt')},"
                    f"{_ang_base('pitch_tgt')})deg "
                    f"调参轮数={_rawc('c1_auto_rounds', '3')}\n"
                )
            else:
                fp.write(f"# 幅度A={amp:g}N 频率f={hz:g}Hz 相位={ph:g}deg 符号={sg} 基值={base}\n")
            fp.write(
                f"# kp_f={_raw('kp_f')} ki_f={_raw('ki_f')} "
                f"i_term_lim={_raw('i_term_lim')} "
                f"max_step_f={_raw('max_step_f')} "
                f"f_min={_raw('f_min')} f_work={_raw('f_work')} fmax_f={_raw('fmax_f')} "
                f"trim_sign={_raw('trim_sign')}\n"
            )
            if self._cl_mode == "c1_position":
                fp.write(
                    f"# 混合模式 {label}目标={_rawc('c1_pos_target')}N "
                    f"{label} Kp/Ki/Kd/积分上限="
                    f"{_rawc('c1_pos_kp')}/{_rawc('c1_pos_ki')}/"
                    f"{_rawc('c1_pos_kd')}/{_rawc('c1_pos_i_limit')} "
                    f"{label}步长={_rawc('c1_pos_step')} 行程={_rawc('c1_pos_travel')} "
                    f"角度Kp/Ki/Kd={_rawc('pos_kp')}/{_rawc('pos_ki')}/{_rawc('pos_kd')} "
                    f"角度步长={_rawc('pos_step')} 死区={_rawc('pos_deadband')} "
                    f"限幅={_rawc('pos_limit')}\n"
                )
                gains = [
                    "C" + str(i + 1) + "=" + "/".join(edit.text().strip() or "默认" for edit in row)
                    for i, row in enumerate(self._hybrid_pi_edits)
                ]
                ff_roll, ff_pitch = (int(check.isChecked()) for check in self._hybrid_ff_checks)
                fp.write(
                    f"# Roll前馈={ff_roll} 系数={_rawc('pos_ff')} "
                    f"Pitch前馈={ff_pitch} 系数={_rawc('pos_ff_pitch')} 逐绳Roll/Pitch PI "
                    + " ".join(gains)
                    + "\n"
                )
            fp.write(
                "# 注意：t_s 从本轮测试文件创建时刻起算；tgt=目标张力[N]；f=实测张力[N]；"
                "trim=本拍位置增量[counts]\n"
            )
            fp.write(
                "t_s,roll_deg,pitch_deg,"
                "f1_tgt,f2_tgt,f3_tgt,f1,f2,f3,"
                "trim1,trim2,trim3,stage,kind,"
                "roll_tgt_deg,pitch_tgt_deg,c1_tgt_n\n"
            )
            self._sine_log_fp = fp
            self._sine_log_path = path
            self._sine_t0_pc = time.perf_counter()
            self._sine_log_n = 0
            self._ctrl_status(f"📄 正弦数据记录 → {path}", log=False)
        except OSError as exc:
            self._sine_log_fp = None
            self._sine_log_path = None
            self._ctrl_status(f"⚠ 正弦记录文件打不开（{exc}）→ 只跑不记", log=False)

    def _sine_log_close(self) -> None:
        fp = getattr(self, "_sine_log_fp", None)
        if fp is not None:
            try:
                fp.close()
            except OSError:
                pass
            self._ctrl_status(
                f"📄 正弦数据已存（{getattr(self, '_sine_log_n', 0)} 行）: "
                f"{os.path.basename(getattr(self, '_sine_log_path', '') or '')}",
                log=False,
            )
        self._sine_log_fp = None

    def _sine_log_row(
        self,
        roll: float,
        pitch: float,
        f_tgt,
        f_meas,
        trim,
        stage: int = -1,
        kind: str = "",
        angle_tgt=None,
        c1_tgt=None,
    ) -> None:
        """写一行（100 Hz，每 10 行 flush 一次；任何异常都不打断控制）。

        `stage`/`kind`：自动调参时标出"第几档、阶跃还是正弦"，
        离线分析靠它切段落；手动正弦时是 `-1`/`sine`。

        `angle_tgt` / `c1_tgt`：
        混合模式要同时看「角度目标 vs 实测」和「C1 目标」，张力模式填 None
        即写空值。追加在末尾是为了不破坏已有 CSV 的列序。
        """
        fp = getattr(self, "_sine_log_fp", None)
        if fp is None:
            return
        try:
            t = time.perf_counter() - (self._sine_t0_pc or time.perf_counter())

            def _num(v):
                if v is None:
                    return ""
                try:
                    f = float(v)
                except (TypeError, ValueError):
                    return ""
                return "%.4f" % f if math.isfinite(f) else ""

            fp.write(
                "%.4f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,"
                "%d,%s,%s,%s,%s\n"
                % (
                    t,
                    roll,
                    pitch,
                    f_tgt[0],
                    f_tgt[1],
                    f_tgt[2],
                    f_meas[0],
                    f_meas[1],
                    f_meas[2],
                    trim[0],
                    trim[1],
                    trim[2],
                    int(stage),
                    str(kind),
                    _num(None if angle_tgt is None else angle_tgt[0]),
                    _num(None if angle_tgt is None else angle_tgt[1]),
                    _num(c1_tgt),
                )
            )
            self._sine_log_n = getattr(self, "_sine_log_n", 0) + 1
            if self._sine_log_n % 10 == 0:
                fp.flush()
        except (OSError, TypeError, ValueError, IndexError):
            self._sine_log_close()

"""直控面板和逐绳使能控件。"""

from __future__ import annotations

import time

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

import wrist.ui.theme as AT
from wrist.settings import SERVO_TARGETS
from wrist.ui.dialogs import RejectDialog


class DirectPanelMixin:
    def _build_control_panel(self) -> QWidget:
        """腕部直控面板：左列=使能/状态/急停/归零/步长，右列=M27-M29 电机块。"""
        box = QGroupBox()
        box.setObjectName("ctrlPanel")
        box.setMinimumWidth(622)
        box.setMaximumWidth(760)
        lay = QVBoxLayout(box)
        lay.setContentsMargins(12, 8, 12, 10)
        lay.setSpacing(10)
        head = QHBoxLayout()
        head.setSpacing(8)
        title = QLabel("腕部直控 M27-M29")
        title.setStyleSheet(
            f"font-size: 13px; font-weight: 600; color: {AT.T('muted')}; padding: 2px;"
        )
        head.addWidget(title)
        self.arm_light = QLabel("● 未使能")
        self.arm_light.setStyleSheet(
            f"font-size: 13px; font-weight: bold; color: {AT.T('muted')}; padding: 2px;"
        )
        head.addWidget(self.arm_light)
        head.addStretch(1)
        lay.addLayout(head)

        # 两列：左=使能/急停/归零/步长（固定宽，按钮列对齐），右=M27-29 逐绳块（自适应）。
        # 用两个真正的容器 widget（而不是裸 layout）才能锁住左列宽度，让右列所有
        # 电机的 −/+/目标框/Go 共用同一组列边界。
        body = QHBoxLayout()
        body.setSpacing(14)
        lay.addLayout(body)
        left_host = QWidget()
        left_host.setFixedWidth(240)
        left = QVBoxLayout(left_host)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(8)
        right_host = QWidget()
        right = QGridLayout(right_host)
        right.setContentsMargins(0, 0, 0, 0)
        right.setHorizontalSpacing(6)
        right.setVerticalSpacing(4)
        right.setColumnMinimumWidth(0, 92)
        right.setColumnStretch(1, 0)
        right.setColumnStretch(2, 0)
        right.setColumnStretch(3, 1)
        right.setColumnMinimumWidth(3, 86)
        right.setColumnMinimumWidth(4, 40)
        body.addWidget(left_host, 0, Qt.AlignTop)
        body.addWidget(right_host, 1, Qt.AlignTop)

        self.roll_label = QLabel("ROLL  --.-°")
        self.roll_label.setStyleSheet(
            f"font-size: 24px; font-weight: bold; color: {AT.T('accent')}; padding: 0;"
        )
        self.roll_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.pitch_label = QLabel("PITCH --.-°")
        self.pitch_label.setStyleSheet(
            f"font-size: 24px; font-weight: bold; color: {AT.T('good')}; padding: 0;"
        )
        self.pitch_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.roll_detail = QLabel("绝对 --.-°  raw --  基准 --")
        self.roll_detail.setObjectName("muted")
        self.pitch_detail = QLabel("绝对 --.-°  raw --  基准 --")
        self.pitch_detail.setObjectName("muted")
        for _w in (self.roll_detail, self.pitch_detail):
            _w.setWordWrap(True)
        left.addWidget(self.roll_label)
        left.addWidget(self.roll_detail)
        left.addWidget(self.pitch_label)
        left.addWidget(self.pitch_detail)
        zero_row = QHBoxLayout()
        zero_row.setSpacing(6)
        tip = "把当前角度记为 0 点参考，Δ 立即归零；随时可按，不影响控制"
        self.zero_roll_btn = QPushButton("ROLL 归零")
        self.zero_roll_btn.setToolTip("ROLL(J16) 零位 = 当前角度。" + tip)
        self.zero_roll_btn.clicked.connect(lambda _=False: self._set_angle_baseline_now(16))
        self.zero_pitch_btn = QPushButton("PITCH 归零")
        self.zero_pitch_btn.setToolTip("PITCH(J17) 零位 = 当前角度。" + tip)
        self.zero_pitch_btn.clicked.connect(lambda _=False: self._set_angle_baseline_now(17))
        self.zero_both_btn = QPushButton("双轴")
        self.zero_both_btn.setToolTip("ROLL+PITCH 同时归零。" + tip)
        self.zero_both_btn.clicked.connect(lambda _=False: self._set_angle_baseline_now(None))
        for b in (self.zero_roll_btn, self.zero_pitch_btn, self.zero_both_btn):
            zero_row.addWidget(b, 1)
        left.addLayout(zero_row)

        self.enable_btn = QPushButton("使能直控（自动归零+保持）")
        self.enable_btn.setStyleSheet("font-weight: bold; padding: 6px;")
        self.enable_btn.clicked.connect(self._on_enable_direct)
        left.addWidget(self.enable_btn)

        estop_row = QHBoxLayout()
        estop_row.setSpacing(6)
        self.stop_btn = QPushButton("⛔ 急停 STOP")
        self.stop_btn.setToolTip(
            "抢占式下发 STOP：先清空待发运动指令、不等记账。\n"
            "固件收到后关闭舵机力矩（不是保持位置）——腕部会松开/下垂，\n"
            "须先支撑腕部并检查残余张力，确认后手动点「使能直控」。"
        )
        self.stop_btn.setStyleSheet(
            f"color: white; background-color: {AT.T('bad')}; font-weight: bold; padding: 8px;"
        )
        self.stop_btn.clicked.connect(self._on_stop)
        estop_row.addWidget(self.stop_btn, 1)
        self.reset_btn = QPushButton("复位")
        self.reset_btn.setFixedWidth(64)
        self.reset_btn.setStyleSheet("padding: 8px;")
        self.reset_btn.setToolTip("清除 E-STOP 锁存与可恢复故障（CMD_RESET）")
        self.reset_btn.clicked.connect(self._on_reset)
        estop_row.addWidget(self.reset_btn)
        left.addLayout(estop_row)
        zero_row = QHBoxLayout()
        zero_row.setSpacing(6)
        self.save_zero_btn = QPushButton("💾 存储零位")
        self.save_zero_btn.setToolTip(
            "记录当前 M27-29 位置与 ROLL/PITCH 编码器零点，存到 wrist_zero.json"
        )
        self.save_zero_btn.clicked.connect(self._save_wrist_zero)
        zero_row.addWidget(self.save_zero_btn, 1)
        self.goto_zero_btn = QPushButton("🎯 回到零位")
        self.goto_zero_btn.setToolTip(
            "可能自动使能。将已勾选电机的存储位置一次下发，动作前核对零位和机械行程。"
        )
        self.goto_zero_btn.clicked.connect(self._goto_wrist_zero)
        zero_row.addWidget(self.goto_zero_btn, 1)
        left.addLayout(zero_row)

        rope_row = QHBoxLayout()
        rope_row.setSpacing(6)
        self.tighten_rope_btn = QPushButton("🪢 一键紧绳")
        self.tighten_rope_btn.setToolTip(
            "切换到力矩模式，将双轴目标力矩设为 0，按预紧下限分配三绳张力。\n"
            "需要有效姿态、三绳使能和新鲜张力。启动失败会恢复原模式和参数。\n"
            "成功后闭环持续运行，腕部可能移动。"
        )
        self.tighten_rope_btn.clicked.connect(self._on_tighten_rope)
        rope_row.addWidget(self.tighten_rope_btn, 1)
        self.release_rope_btn = QPushButton("🪢 一键松绳")
        self.release_rope_btn.setToolTip(
            "将已勾选的绳沿收绳反方向分 5 步放松，计划每绳 2500 counts。\n"
            "需要使能并退出闭环。此动作不要求新鲜张力，执行前核对实际可放绳行程。"
        )
        self.release_rope_btn.clicked.connect(self._on_release_rope)
        rope_row.addWidget(self.release_rope_btn, 1)
        left.addLayout(rope_row)

        step_row = QHBoxLayout()
        step_row.setSpacing(6)
        step_row.addWidget(QLabel("步长"))
        self.step_combo = QComboBox()
        self.step_combo.addItems(["100", "250", "500", "1000", "2000"])
        self.step_combo.setCurrentIndex(2)
        step_row.addWidget(self.step_combo)
        self.step_combo.setFixedWidth(96)
        step_row.addStretch(1)
        left.addLayout(step_row)
        # 步长快捷档：一键切换（与下拉框同步，按钮文字随选中的档位高亮）
        preset_row = QHBoxLayout()
        preset_row.setSpacing(6)
        self.step_preset_btns = []
        for s in ("100", "500", "1000", "2000"):
            b = QPushButton(s)
            b.setCheckable(True)
            b.setMinimumHeight(26)
            b.clicked.connect(lambda _=False, ss=s: self.step_combo.setCurrentText(ss))
            preset_row.addWidget(b, 1)
            self.step_preset_btns.append(b)
        left.addLayout(preset_row)
        self._sync_step_presets()

        self.motor_info = {}
        self.jog_buttons = []
        for i, m in enumerate(SERVO_TARGETS):
            row0 = i * 2
            # 逐绳使能开关：替代原 "Mxx" 标签。缆号按 MOTOR_FOR_CABLE 动态算，
            # 换序时标签跟着换（如 M28·C3）。默认勾选=与旧行为一致，布局持久化。
            cable = self._cable_label(m)
            tag = QCheckBox(f"M{m}" + (f"·{cable}" if cable else ""))
            tag.setChecked(True)
            tag.setMinimumWidth(72)
            tag.setToolTip(
                f"使能开关：勾选后 M{m}"
                + (f"（拉 {cable} 缆）" if cable else "")
                + "才会被使能并接收命令。\n"
                "未勾选：使能时不纳入活动域/归零/在线检查，点动、Go、回零、闭环\n"
                "一律跳过它、不下发任何命令（扭矩保持现状，复位/急停后断扭）。\n"
                "一根都没勾 → 拒绝使能；闭环运行中改勾选 → 先停闭环。"
            )
            tag.toggled.connect(lambda checked, mm=m: self._on_cable_enable_toggled(mm, checked))
            self.cable_enable_checks[m] = tag
            right.addWidget(tag, row0, 0, Qt.AlignVCenter)
            minus = QPushButton(f"−{self._step()}")
            plus = QPushButton(f"＋{self._step()}")
            self.jog_buttons_by_motor[m] = [minus, plus]
            for b, d, col in ((minus, -1, 1), (plus, 1, 2)):
                b.setMinimumWidth(50)
                b.setAutoRepeat(True)
                b.setAutoRepeatDelay(280)
                b.setAutoRepeatInterval(90)
                b.clicked.connect(lambda _=False, mm=m, dd=d: self._jog(mm, dd * self._step()))
                b.setEnabled(False)
                self.jog_buttons.append(b)
                right.addWidget(b, row0, col)
            # 手动目标行：相对上次目标输入 + Go（回车同效）
            edit = QLineEdit()
            edit.setPlaceholderText(f"M{m} 增量")
            edit.setToolTip(f"M{m} 手动目标：填相对上次目标的 counts 增量，回车或点 Go 发送")
            edit.setInputMethodHints(Qt.ImhDigitsOnly | Qt.ImhLatinOnly)
            edit.setMinimumWidth(86)
            go = QPushButton("Go")
            go.setFixedWidth(40)
            edit.returnPressed.connect(lambda mm=m, ed=edit: self._send_manual_target(mm, ed))
            go.clicked.connect(lambda _=False, mm=m, ed=edit: self._send_manual_target(mm, ed))
            right.addWidget(edit, row0, 3)
            right.addWidget(go, row0, 4)
            self.target_edits[m] = edit
            self.go_buttons[m] = go
            info = QLabel("未使能")
            info.setStyleSheet(f"color: {AT.T('muted')}; font-size: 11px; padding-left: 4px;")
            info.setWordWrap(True)  # 长状态行允许换行，不撑宽右列
            right.addWidget(info, row0 + 1, 0, 1, 5)
            self.motor_info[m] = info
        right.setRowStretch(len(SERVO_TARGETS) * 2, 1)

        def _refresh_jog_labels():
            for b in self.jog_buttons:
                step = self._step()
                b.setText(f"−{step}" if "−" in b.text() else f"＋{step}")

        self.step_combo.currentIndexChanged.connect(lambda _=0: _refresh_jog_labels())
        self.step_combo.currentTextChanged.connect(lambda _=0: self._sync_step_presets())
        _refresh_jog_labels()

        speed_row = QHBoxLayout()
        self.ramp_check = QCheckBox("限速斜坡")
        self.ramp_check.setChecked(True)
        self.ramp_check.setToolTip("点动和 Go 按最大速率每 50 ms 分步发送；连按会累加到斜坡终点")
        speed_row.addWidget(self.ramp_check)
        speed_row.addWidget(QLabel("最大"))
        self.ramp_rate_spin = QSpinBox()
        self.ramp_rate_spin.setRange(100, 50000)
        self.ramp_rate_spin.setValue(3000)
        self.ramp_rate_spin.setSuffix(" c/s")
        self.ramp_rate_spin.setFixedWidth(120)
        speed_row.addWidget(self.ramp_rate_spin)
        speed_row.addStretch(1)
        lay.addLayout(speed_row)
        lay.addWidget(self._build_closed_loop_panel())

        self.ctrl_status = QLabel("未使能")
        self.ctrl_status.setWordWrap(True)
        self.ctrl_status.setObjectName("muted")
        lay.addWidget(self.ctrl_status)
        self.ctrl_log = QPlainTextEdit()
        self.ctrl_log.setReadOnly(True)
        self.ctrl_log.setMaximumHeight(120)
        self.ctrl_log.setPlaceholderText("控制操作日志")
        lay.addWidget(self.ctrl_log)
        lay.addStretch(1)
        return box

    def _step(self) -> int:
        return int(self.step_combo.currentText())

    def _sync_step_presets(self) -> None:
        cur = self.step_combo.currentText()
        for b in getattr(self, "step_preset_btns", []):
            b.setChecked(b.text() == cur)
            b.setStyleSheet("font-weight: bold;" if b.text() == cur else "")

    def _ctrl_status(self, text: str, log: bool = True) -> None:
        if not self._in_gui_thread():
            self._ui_call(self._ctrl_status, text, log)
            return
        self.ctrl_status.setText(text)
        if log:
            stamp = time.strftime("%H:%M:%S")
            self.ctrl_log.appendPlainText(f"[{stamp}] {text}")
            # 日志上限，防止无限增长
            doc = self.ctrl_log.document()
            if doc.blockCount() > 200:
                self.ctrl_log.setPlainText(
                    "\n".join(self.ctrl_log.toPlainText().splitlines()[-150:])
                )

    def _reject(self, gate: str, reason: str, recheck=None) -> None:
        """门禁拒绝统一出口：状态行(持久) + GATE_REJECT 取证 + 居中弹窗。

        - 文案保持各门禁原文（测试断言/习惯不变）；
        - recheck：零参纯读 callable，返回 None=条件已满足 / str=仍不满足的
          原因，供弹窗每秒复查，调用时不得改变控制状态。
        - 弹窗语义见 RejectDialog docstring：不锁主窗、不自动消失、合并防风暴。
        """
        self._ctrl_status(reason, log=True)
        self._safety("GATE_REJECT", gate=gate, reason=reason)
        dlg = self._reject_dlg
        if dlg is None:
            dlg = self._reject_dlg = RejectDialog(self)
        dlg.push(gate, reason, recheck)

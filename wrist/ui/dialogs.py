"""主题设置和操作拒绝提示。"""

from __future__ import annotations

from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QColorDialog,
    QDialog,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

import wrist.ui.theme as AT


class CustomThemeDialog(QDialog):
    """自定义配色：逐槽取色器；保存后随布局持久化（未设槽继承夜间预设）。"""

    def __init__(self, parent, overrides):
        super().__init__(parent)
        self.setWindowTitle("自定义配色")
        self.setMinimumWidth(360)
        self.overrides = dict(overrides or {})
        grid = QGridLayout()
        grid.setSpacing(6)
        self._btns = {}
        for i, slot in enumerate(AT.EDITABLE_SLOTS):
            grid.addWidget(QLabel(AT.SLOT_LABELS[slot]), i // 2, (i % 2) * 2)
            btn = QPushButton()
            btn.setFixedHeight(26)
            btn.clicked.connect(lambda _=False, s=slot: self._pick(s))
            grid.addWidget(btn, i // 2, (i % 2) * 2 + 1)
            self._btns[slot] = btn
        self._sync()
        box = QVBoxLayout(self)
        box.addLayout(grid)
        hint = QLabel("保存并应用后随布局记住；分类色与其余槽继承夜间预设")
        hint.setObjectName("muted")
        box.addWidget(hint)
        row = QHBoxLayout()
        ok = QPushButton("保存并应用")
        ok.setObjectName("primary")
        ok.clicked.connect(self.accept)
        cancel = QPushButton("取消")
        cancel.clicked.connect(self.reject)
        row.addStretch(1)
        row.addWidget(cancel)
        row.addWidget(ok)
        box.addLayout(row)

    def _color(self, slot):
        return self.overrides.get(slot, AT.PRESETS["night"][slot])

    def _sync(self):
        for slot, btn in self._btns.items():
            color = self._color(slot)
            btn.setText(color)
            btn.setStyleSheet(f"background:{color}; color:#ffffff; border:none; border-radius:6px;")

    def _pick(self, slot):
        color = QColorDialog.getColor(
            QColor(self._color(slot)), self, f"选择 {AT.SLOT_LABELS[slot]}"
        )
        if color.isValid():
            self.overrides[slot] = color.name()
            self._sync()


class RejectDialog(QWidget):
    """非阻塞地显示被拒绝的操作和原因，按当前反馈复查条件。"""

    MAX_ITEMS = 3

    def __init__(self, scope: QWidget):
        super().__init__(scope)
        self._scope = scope
        self._items = []  # [(gate, reason)]，保留末 MAX_ITEMS 条
        self._count = 0  # 自上次关闭以来的拒绝总次数
        self._recheck = None
        self._recheck_failed = False
        self._drag_off = None
        self._verb = "被拒"
        self.setFixedWidth(460)
        self._build_ui()
        self._recheck_timer = QTimer(self)
        self._recheck_timer.setInterval(1000)
        self._recheck_timer.timeout.connect(self._recheck_tick)
        self.hide()

    # ---------------------------------------------------------------- UI
    def _build_ui(self) -> None:
        self.setObjectName("reject_dialog")
        self.setAttribute(Qt.WA_StyledBackground, True)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)

        self._bar = QWidget()
        self._bar.setAttribute(Qt.WA_StyledBackground, True)
        self._bar.setStyleSheet(f"background:{AT.T('bad')};")
        self._bar.installEventFilter(self)
        bh = QHBoxLayout(self._bar)
        bh.setContentsMargins(12, 6, 6, 6)
        self._title = QLabel("⛔ 被拒")
        self._title.setStyleSheet(
            "color:white; font-weight:700; font-size:13px; border:none; background:transparent;"
        )
        bh.addWidget(self._title, 1)
        close_btn = QPushButton("✕")
        close_btn.setFixedWidth(26)
        close_btn.setStyleSheet(
            "color:white; font-weight:700; font-size:13px; border:none; background:transparent;"
        )
        close_btn.clicked.connect(self._dismiss)
        bh.addWidget(close_btn)
        lay.addWidget(self._bar)

        body = QWidget()
        body.setAttribute(Qt.WA_StyledBackground, True)
        body.setStyleSheet(f"background:{AT.T('panel')};")
        bv = QVBoxLayout(body)
        bv.setContentsMargins(14, 10, 14, 10)
        bv.setSpacing(8)
        self._body = QLabel()
        self._body.setWordWrap(True)
        self._body.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self._body.setStyleSheet(
            f"color:{AT.T('text')}; font-size:12.5px; border:none; background:transparent;"
        )
        bv.addWidget(self._body)
        self._status = QLabel()
        self._status.setWordWrap(True)
        bv.addWidget(self._status)
        btns = QHBoxLayout()
        btns.setSpacing(10)
        self._estop_btn = QPushButton("⛔ 急停")
        self._estop_btn.clicked.connect(self._on_estop)
        self._know_btn = QPushButton("知道了")
        self._know_btn.clicked.connect(self._dismiss)
        btns.addWidget(self._estop_btn)
        btns.addStretch(1)
        btns.addWidget(self._know_btn)
        bv.addLayout(btns)
        lay.addWidget(body)
        self._apply_theme()

    def _apply_theme(self) -> None:
        self.setStyleSheet(
            f"#reject_dialog{{background:{AT.T('panel')}; border:1px solid {AT.T('bad')};}}"
        )
        self._estop_btn.setStyleSheet(
            f"color:white; background:{AT.T('bad')}; font-weight:700;"
            f" border:none; border-radius:5px; padding:7px 16px;"
        )
        self._know_btn.setStyleSheet(
            f"color:{AT.T('text')}; background:{AT.T('input')};"
            f" font-weight:600; border:1px solid {AT.T('input_line')};"
            f" border-radius:5px; padding:7px 22px;"
        )

    # ------------------------------------------------------------ 事件
    def eventFilter(self, obj, ev):
        """在父窗坐标系内拖动标题栏，避免全局坐标造成弹窗跳动。"""
        if obj is not getattr(self, "_bar", None):
            return super().eventFilter(obj, ev)
        t = ev.type()
        if t == QEvent.MouseButtonPress and ev.button() == Qt.LeftButton:
            parent = self.parentWidget()
            if parent is not None:
                self._drag_off = parent.mapFromGlobal(ev.globalPosition().toPoint()) - self.pos()
            return False
        if t == QEvent.MouseMove and self._drag_off is not None:
            parent = self.parentWidget()
            if parent is None:
                return False
            target = parent.mapFromGlobal(ev.globalPosition().toPoint()) - self._drag_off
            g = parent.rect()
            self.move(
                max(0, min(target.x(), g.width() - self.width())),
                max(0, min(target.y(), g.height() - self.height())),
            )
            return False
        if t == QEvent.MouseButtonRelease:
            self._drag_off = None
        return super().eventFilter(obj, ev)

    # ------------------------------------------------------------ 行为
    def push(self, gate: str, reason: str, recheck=None, verb: str = "被拒") -> None:
        """推送一条拒绝/停止通知（新条目或未关期间的合并条目）。

        verb：标题动词（拒绝=被拒；一键紧绳会话的停环通知=已停止）。"""
        self._items.append((gate, reason))
        del self._items[: -self.MAX_ITEMS]
        self._count += 1
        self._recheck = recheck
        self._recheck_failed = False
        self._verb = verb
        was_hidden = not self.isVisible()
        self._refresh()
        self.adjustSize()
        if was_hidden:
            self._center()
        self.show()
        self.raise_()
        if self._recheck is not None:
            self._recheck_tick()  # 立即出一次状态，不等满 1s
            if not self._recheck_failed:  # 首查即炸 → 已停表，不再拉起
                self._recheck_timer.start()
        else:
            self._recheck_timer.stop()
            self._status.hide()

    def _center(self) -> None:
        parent = self.parentWidget()
        if parent is None:
            return
        g = parent.rect()
        self.move((g.width() - self.width()) // 2, max(0, (g.height() - self.height()) // 2 - 40))

    def _refresh(self) -> None:
        gate = self._items[-1][0] if self._items else ""
        count = f"（共 {self._count} 次，已合并）" if self._count > 1 else ""
        self._title.setText(f"⛔ {gate} {self._verb}{count}")
        self._body.setText("\n".join(f"• [{g}] {r}" for g, r in self._items))

    def _recheck_tick(self) -> None:
        """1Hz 复查当初拒你的门禁：显示 ✅可重试 / ❌仍不满足+原因。"""
        if self._recheck is None or self._recheck_failed:
            return
        self._status.show()
        try:
            reason = self._recheck()
        except Exception as exc:  # 复查应是纯读；万一炸：报一次即闩死，不打断 UI
            self._recheck_failed = True
            self._recheck_timer.stop()
            self._status.setStyleSheet(
                f"color:{AT.T('warn')}; font-size:12px; border:none; background:transparent;"
            )
            self._status.setText(f"⚠ 复查异常，已停止自动复查：{exc}")
            self.adjustSize()
            return
        if reason:
            self._status.setStyleSheet(
                f"color:{AT.T('bad')}; font-size:12px; font-weight:600;"
                f" border:none; background:transparent;"
            )
            self._status.setText(f"❌ 仍不满足：{reason}")
        else:
            self._status.setStyleSheet(
                f"color:{AT.T('good')}; font-size:12px; font-weight:600;"
                f" border:none; background:transparent;"
            )
            self._status.setText("✅ 条件已满足，可重试（关窗不改变任何状态）")
        # 文案变长会撑高状态行 → 重算高度并钳回父窗可见区
        self.adjustSize()
        self._clamp_into_parent()

    def _clamp_into_parent(self) -> None:
        parent = self.parentWidget()
        if parent is None:
            return
        g = parent.rect()
        self.move(
            max(0, min(self.x(), g.width() - self.width())),
            max(0, min(self.y(), g.height() - self.height())),
        )

    def _dismiss(self) -> None:
        """「知道了」/✕：只关窗并清零重计——不触发、不放行任何控制动作。"""
        self._recheck_timer.stop()
        self._recheck = None
        self._items = []
        self._count = 0
        self.hide()

    def _on_estop(self) -> None:
        self._dismiss()
        self._scope._on_stop()

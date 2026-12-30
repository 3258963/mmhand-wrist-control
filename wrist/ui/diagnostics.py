"""舵机信息、参数监视和调参窗口。"""

from __future__ import annotations

import csv
import io
import math
import time
from datetime import datetime

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

import wrist.ui.theme as AT
from wrist.channels import ENCODER_MASK, MOTOR_FOR_CABLE
from wrist.hardware.p4.generated_upper_protocol import (
    STATE_SYNC_SERVO_LOGICAL_RANGE as _SYNC_LOGICAL_RANGE,
)
from wrist.hardware.p4.protocol import build_state_sync_request_cmd
from wrist.recording.export import safe_export_path
from wrist.settings import SERVO_TARGETS


class WatchTile(QLabel):
    """参数块：右键删除。富文本两行（小灰标题 + 大值），无滚动。"""

    removed = None  # 由窗口注入回调

    def mousePressEvent(self, ev):
        if ev.button() == Qt.RightButton and self.removed is not None:
            self.removed(self.property("param_key"))


class ServoInfoWindow(QWidget):
    """舵机信息窗：每台电机的实时状态 + 会话逻辑行程。

    数据全部来自已有上行，不需要改固件：
      · `0x03 SERVO_ANGLE`  → ABS
      · `0x09 SERVO_RAW`    → 单圈 raw
      · `0x05 SERVO_TELEM`  → 速度/负载/电流/电压/温度
      · `0x13 SERVO_LOGICAL_RANGE` → 逻辑行程 min/max（点「读取行程」发 0xED 请求）
    舵机 EEPROM 里的 P/D/I/力矩限制/加速度，目前协议没有读命令（要改固件）。
    """

    COLS = [
        "电机",
        "ID",
        "在线",
        "ABS",
        "raw",
        "速度 c/s",
        "负载",
        "电流",
        "电压 V",
        "温度 ℃",
        "逻辑min",
        "逻辑max",
        "行程",
        "起点",
        "目标",
        "累计",
    ]

    def __init__(self, scope):
        super().__init__(scope)
        self.scope = scope
        self.setWindowTitle("舵机信息（M27-M29）")
        self.setMinimumWidth(980)
        self.setWindowFlag(Qt.Window, True)
        root = QVBoxLayout(self)
        bar = QHBoxLayout()
        btn_read = QPushButton("🔄 读取行程")
        btn_read.setToolTip("向 P4 请求 30 路会话逻辑行程（CMD_STATE_SYNC_REQUEST, bit2）")
        btn_read.clicked.connect(self.request_range)
        bar.addWidget(btn_read)
        btn_csv = QPushButton("💾 导出 CSV")
        btn_csv.clicked.connect(self.export_csv)
        bar.addWidget(btn_csv)
        self.note = QLabel("逻辑行程 = P4 上电会话可达范围；EEPROM 的 P/D/I/力矩限制需固件支持")
        self.note.setObjectName("muted")
        bar.addWidget(self.note, 1)
        root.addLayout(bar)

        self.table = QTableWidget(len(SERVO_TARGETS), len(self.COLS))
        self.table.setHorizontalHeaderLabels(self.COLS)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        _hdr = self.table.horizontalHeader()
        _hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        _hdr.setStretchLastSection(False)
        _hdr.setDefaultAlignment(Qt.AlignCenter)
        self.table.verticalHeader().setDefaultSectionSize(28)
        root.addWidget(self.table, 1)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(200)  # 5Hz：只刷 3 行 16 列，开销可忽略
        self._refresh()

    # 数据
    def _row_values(self, m: int) -> list:
        sc = self.scope
        ch = sc.channels

        def last(name, default=None):
            c = ch.get(name)
            v = c.buf.last() if c is not None else None
            return default if v is None or math.isnan(v) else v

        abs_v = last(f"m{m}_abs")
        raw_v = last(f"m{m}_raw")
        spd = last(f"m{m}_speed")
        load = last(f"m{m}_load")
        cur = last(f"m{m}_current")
        volt = last(f"m{m}_volt")
        temp = last(f"m{m}_temp")
        rng = getattr(sc, "servo_range", None)
        lo = hi = None
        if rng and (int(rng.get("bitmap", 0)) >> m) & 1:
            lo, hi = rng["min"][m], rng["max"][m]
        online = "●" if sc._motor_enabled(m) and abs_v is not None else "○"
        origin = sc._motor_origin.get(m)
        tgt = sc.targets.get(m)
        acc = (int(abs_v) - int(origin)) if (abs_v is not None and origin is not None) else None

        def fmt(v, nd=0):
            return "—" if v is None else f"{v:+.{nd}f}"

        return [
            f"M{m}",
            str(m),
            online,
            fmt(abs_v),
            fmt(raw_v),
            fmt(spd),
            fmt(load),
            fmt(cur),
            fmt(volt, 1),
            fmt(temp, 0),
            fmt(lo),
            fmt(hi),
            ("—" if (lo is None or hi is None) else f"{hi - lo}"),
            fmt(origin),
            fmt(tgt),
            fmt(acc),
        ]

    def _refresh(self) -> None:
        for r, m in enumerate(SERVO_TARGETS):
            for c, v in enumerate(self._row_values(m)):
                if self.table.item(r, c) is None:
                    item = QTableWidgetItem(v)
                    item.setTextAlignment(Qt.AlignCenter)
                    self.table.setItem(r, c, item)
                elif self.table.item(r, c).text() != v:
                    self.table.item(r, c).setText(v)

    # 动作
    def request_range(self) -> None:
        """请求 P4 回传 30 路会话逻辑行程。"""
        sc = self.scope
        if sc.rx_thread is None:
            sc._ctrl_status("舵机信息：未连接，无法读取行程", log=False)
            return
        ok = sc.rx_thread.send(build_state_sync_request_cmd(_SYNC_LOGICAL_RANGE))
        sc._ctrl_status("舵机信息：已请求逻辑行程" if ok else "舵机信息：请求发送失败", log=False)

    def export_csv(self) -> None:
        """把当前表导出 CSV（UTF-8-BOM，Excel 可直接开）。"""
        name = "servo_info_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
        rows = [
            [
                self.table.item(r, c).text() if self.table.item(r, c) else ""
                for c in range(len(self.COLS))
            ]
            for r in range(self.table.rowCount())
        ]
        buf = io.StringIO(newline="")
        w = csv.writer(buf)
        w.writerow(self.COLS)
        w.writerows(rows)
        path = safe_export_path(name)
        if path is None:
            self.scope._ctrl_status("舵机信息：导出失败（路径校验不过）", log=False)
            return
        try:
            path.write_text(buf.getvalue(), encoding="utf-8-sig", newline="")
        except OSError as exc:
            self.scope._ctrl_status(f"舵机信息：导出失败 {exc}", log=False)
            return
        self.scope._ctrl_status(f"舵机信息：已导出 → {name}", log=False)

    def closeEvent(self, ev):  # noqa: N802
        self._timer.stop()
        self.scope.servo_info_window = None
        super().closeEvent(ev)


class ParameterWatchWindow(QWidget):
    """独立参数监视窗：自选参数平铺、60Hz 刷新、可置顶、随主窗关闭。"""

    def __init__(self, scope):
        super().__init__(scope)
        self.scope = scope
        self.setWindowTitle("参数监视（右键块删除 / 下拉添加）")
        self.setMinimumWidth(480)
        self.setWindowFlag(Qt.Window, True)
        root = QVBoxLayout(self)
        self.grid = QGridLayout()
        self.grid.setSpacing(6)
        root.addLayout(self.grid)
        bottom = QHBoxLayout()
        self.add_combo = QComboBox()
        self.add_combo.setMinimumHeight(30)
        self.add_combo.currentIndexChanged.connect(self._on_add)
        bottom.addWidget(self.add_combo, 1)
        self.top_check = QCheckBox("置顶")
        self.top_check.toggled.connect(self._on_top)
        bottom.addWidget(self.top_check)
        root.addLayout(bottom)
        self.tiles = []  # [(key, WatchTile)]
        self._registry = None  # 注册表缓存：见 _reg()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(16)  # 60Hz：只刷十来个数字块，实测 ~0.05ms/次
        self._rebuild_combo()

    def closeEvent(self, ev):
        """关窗统一出口（按钮/X/主窗级联）：停表 + 释放 scope 引用 + 销毁。

        与 RTensionWindow.closeEvent 同因：X 关闭只 hide，隐藏窗定时器会一直跑。
        """
        self._timer.stop()
        w = self.scope
        if getattr(w, "watch_window", None) is self:
            w.watch_window = None
        self.deleteLater()
        super().closeEvent(ev)

    # 参数注册表：key -> (名称, 取值函数)
    @staticmethod
    def registry(w):
        import math as _m

        def ang(j):
            raw = w._enc_filt_raw.get(j)
            if raw is None:
                return None
            cur = w._axis_deg(j, raw)
            b = w.angle_baseline.get(j)
            return cur if b is None else w._angle_delta(cur, b)

        def fval(key, default=0.0):
            return w._cl_fval(key, default, -1e9, 1e9)

        def num(v, unit="", digits=2):
            if v is None or (isinstance(v, float) and _m.isnan(v)):
                return "--"
            return f"{v:+.{digits}f}{unit}" if isinstance(v, float) else f"{v}{unit}"

        reg = {}
        reg["roll_cur"] = ("ROLL 当前°", lambda: num(ang(16), ""))
        reg["roll_tgt"] = ("ROLL 目标°", lambda: num(fval("roll_tgt"), ""))
        reg["roll_err"] = ("ROLL 误差°", lambda: num(fval("roll_tgt") - (ang(16) or 0.0), ""))
        reg["roll_base"] = ("ROLL 基准°", lambda: num(w.angle_baseline.get(16), ""))
        reg["pitch_cur"] = ("PITCH 当前°", lambda: num(ang(17), ""))
        reg["pitch_tgt"] = ("PITCH 目标°", lambda: num(fval("pitch_tgt"), ""))
        reg["pitch_err"] = ("PITCH 误差°", lambda: num(fval("pitch_tgt") - (ang(17) or 0.0), ""))
        reg["pitch_base"] = ("PITCH 基准°", lambda: num(w.angle_baseline.get(17), ""))
        for m in MOTOR_FOR_CABLE:
            buf = w.channels[f"m{m}_abs"].buf
            origin = w._motor_origin.get(m)
            reg[f"m{m}_abs"] = (f"M{m} 实际", lambda b=buf: num(b.last(), "", 0))
            reg[f"m{m}_tgt"] = (f"M{m} 目标", lambda mm=m: num(w.targets.get(mm), "", 0))
            reg[f"m{m}_off"] = (
                f"M{m} 累计",
                lambda b=buf, o=origin: (
                    "--" if o is None or _m.isnan(b.last()) else f"{int(b.last()) - o:+d}"
                ),
            )
            reg[f"m{m}_load"] = (
                f"M{m} 负载",
                lambda mm=m: num(w.channels[f"m{m}_load"].buf.last(), "", 1),
            )
            reg[f"m{m}_cur"] = (
                f"M{m} 电流",
                lambda mm=m: num(w.channels[f"m{m}_current"].buf.last(), "", 1),
            )
            reg[f"m{m}_volt"] = (
                f"M{m} 电压",
                lambda mm=m: num(w.channels[f"m{m}_volt"].buf.last(), "V", 1),
            )
            reg[f"m{m}_temp"] = (
                f"M{m} 温度",
                lambda mm=m: num(w.channels[f"m{m}_temp"].buf.last(), "°C", 1),
            )
            reg[f"m{m}_spd"] = (
                f"M{m} 速度",
                lambda mm=m: num(w.channels[f"m{m}_speed"].buf.last(), "", 0),
            )
        for m in MOTOR_FOR_CABLE:
            reg[f"r_roll_m{m}"] = (
                f"R:ROLL→M{m}",
                lambda mm=m: num(w._cl_gain_vals.get(mm, (0.0, 0.0))[0], "", 2),
            )
            reg[f"r_pitch_m{m}"] = (
                f"R:PITCH→M{m}",
                lambda mm=m: num(w._cl_gain_vals.get(mm, (0.0, 0.0))[1], "", 2),
            )
        reg["cl_state"] = ("闭环", lambda: "运行中" if w.cl_enabled else "停止")
        reg["cl_kp"] = ("Kp", lambda: num(fval("kp"), ""))
        reg["cl_dead"] = ("死区°", lambda: num(fval("deadband"), ""))
        reg["cl_limit"] = ("限幅°", lambda: num(fval("limit"), ""))
        reg["sys_state"] = (
            "系统状态",
            lambda: (
                "直控"
                if w.status_info.get("control_mode") == 1
                else str(w.status_info.get("state"))
            ),
        )
        reg["online_enc"] = (
            "磁编在线",
            lambda: f"{(w.status_info.get('encoder_online', 0) & ENCODER_MASK).bit_count()}/2",
        )
        reg["online_srv"] = (
            "M27-29在线",
            lambda: (
                f"{sum(1 for m in MOTOR_FOR_CABLE if w.status_info.get('servo_online', 0) >> m & 1)}/3"
            ),
        )
        return reg

    # 块管理
    def _reg(self):
        """注册表缓存：键/名称/取值函数全是静态的（lambda 运行时读 scope 活
        数据），60Hz _refresh 不必每次重建整个 dict + 30 个闭包。"""
        if self._registry is None:
            self._registry = self.registry(self.scope)
        return self._registry

    def add_param(self, key):
        if any(k == key for k, _ in self.tiles):
            return
        reg = self._reg()
        if key not in reg:
            return
        tile = WatchTile()
        tile.setProperty("param_key", key)
        tile.removed = self.remove_param
        tile.setObjectName("tile")
        self.tiles.append((key, tile))
        self._layout_tiles()
        self._rebuild_combo()
        self._refresh()

    def remove_param(self, key):
        self.tiles = [(k, t) for k, t in self.tiles if k != key]
        self._rebuild_combo()
        self._layout_tiles()

    def _layout_tiles(self):
        while self.grid.count():
            it = self.grid.takeAt(0)
            if it.widget():
                self.grid.removeWidget(it.widget())
                it.widget().setParent(None)
        cols = 2
        for i, (_, tile) in enumerate(self.tiles):
            self.grid.addWidget(tile, i // cols, i % cols)
        self.adjustSize()

    def _rebuild_combo(self):
        reg = self._reg()
        used = {k for k, _ in self.tiles}
        self.add_combo.blockSignals(True)
        self.add_combo.clear()
        self.add_combo.addItem("＋ 添加参数…")
        for k in sorted(reg):
            if k not in used:
                self.add_combo.addItem(reg[k][0], k)
        self.add_combo.blockSignals(False)

    def _on_add(self, idx):
        if idx <= 0:
            return
        key = self.add_combo.itemData(idx)
        self.add_combo.setCurrentIndex(0)
        if key:
            self.add_param(key)

    def _on_top(self, checked):
        self.setWindowFlag(Qt.WindowStaysOnTopHint, checked)
        self.show()

    def _refresh(self):
        reg = self._reg()
        for key, tile in self.tiles:
            name, getter = reg.get(key, ("?", lambda: "--"))
            try:
                val = getter()
            except Exception:
                val = "--"
            tile.setText(
                f"<div style='color:{AT.T('muted')};font-size:11px'>{name}</div>"
                f"<div style='color:{AT.T('text')};font-size:19px;font-weight:bold'>{val}</div>"
            )


class AutoTuneWindow(QDialog):
    """独立小窗口：自动调参（张力环 / 阻抗环）。

    界面三块：
      ① 张力环：Kp / Ki / 积分上限 / 每拍限幅（都支持 "12,15,11" 逐缆）+ 轮数
      ② 阻抗环：K roll/pitch、D roll/pitch、τmax、死区 + 轮数
      ③ ☑ 让程序按指标自动改参（关掉 = 只跑测试、不改参数）
    底部：开始 / 停止 / 应用到主界面 / 关闭 + 只读日志。
    """

    _FIELDS_TENSION = (
        ("kp_f", "Kp_f"),
        ("ki_f", "Ki_f"),
        ("i_term_lim", "积分上限"),
        ("max_step_f", "每拍限幅"),
    )
    _FIELDS_IMP = (
        ("k_roll", "K roll"),
        ("k_pitch", "K pitch"),
        ("d_roll", "D roll"),
        ("d_pitch", "D pitch"),
        ("tau_r_max", "τmax roll"),
        ("tau_p_max", "τmax pitch"),
        ("imp_deadband", "死区°"),
        ("preload", "预紧N"),
    )

    def __init__(self, main):
        super().__init__(main)
        self._main = main
        self.setWindowTitle("自动调参")
        self.setWindowFlag(Qt.Window, True)
        self.resize(460, 560)
        root = QVBoxLayout(self)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)

        self._edits = {}

        # ---- ① 张力环
        g1 = QGroupBox("张力环（阶跃 + 5 档正弦）")
        v1 = QVBoxLayout(g1)
        for key, label in self._FIELDS_TENSION:
            row = QHBoxLayout()
            lb = QLabel(label)
            lb.setFixedWidth(76)
            ed = QLineEdit()
            ed.setFixedWidth(200)
            ed.setAlignment(Qt.AlignCenter)
            self._edits[key] = ed
            row.addWidget(lb)
            row.addWidget(ed)
            row.addStretch(1)
            v1.addLayout(row)
        self.sp_tension_rounds = QSpinBox()
        self.sp_tension_rounds.setRange(1, 6)
        self.sp_tension_rounds.setValue(3)
        r1 = QHBoxLayout()
        lb = QLabel("轮数")
        lb.setFixedWidth(76)
        r1.addWidget(lb)
        r1.addWidget(self.sp_tension_rounds)
        r1.addStretch(1)
        v1.addLayout(r1)
        root.addWidget(g1)

        # ---- ② 阻抗环
        g2 = QGroupBox("阻抗环（角度阶跃 26 s/轮）")
        v2 = QVBoxLayout(g2)
        for key, label in self._FIELDS_IMP:
            row = QHBoxLayout()
            lb = QLabel(label)
            lb.setFixedWidth(76)
            ed = QLineEdit()
            ed.setFixedWidth(200)
            ed.setAlignment(Qt.AlignCenter)
            self._edits[key] = ed
            row.addWidget(lb)
            row.addWidget(ed)
            row.addStretch(1)
            v2.addLayout(row)
        self.sp_imp_rounds = QSpinBox()
        self.sp_imp_rounds.setRange(1, 6)
        self.sp_imp_rounds.setValue(3)
        r2 = QHBoxLayout()
        lb = QLabel("轮数")
        lb.setFixedWidth(76)
        r2.addWidget(lb)
        r2.addWidget(self.sp_imp_rounds)
        r2.addStretch(1)
        v2.addLayout(r2)
        root.addWidget(g2)

        self.chk_auto_apply = QCheckBox("让程序按指标自动改参（关掉 = 只跑测试）")
        self.chk_auto_apply.setChecked(True)
        root.addWidget(self.chk_auto_apply)

        # ---- 按钮
        btns = QHBoxLayout()
        self.btn_start = QPushButton("▶ 开始（当前模式的环）")
        self.btn_stop = QPushButton("■ 停止")
        self.btn_apply = QPushButton("应用到主界面")
        self.btn_close = QPushButton("关闭")
        self.btn_start.clicked.connect(self._on_start)
        self.btn_stop.clicked.connect(self._on_stop)
        self.btn_apply.clicked.connect(self._on_apply)
        self.btn_close.clicked.connect(self.close)
        for b in (self.btn_start, self.btn_stop, self.btn_apply, self.btn_close):
            btns.addWidget(b)
        root.addLayout(btns)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(400)
        root.addWidget(self.log_view, 1)

        self.reload_from_main()
        self.append_log("自动调参窗口就绪：填好参数 → 选好模式 → 点「开始」")

    # ---- 与主界面同步
    def reload_from_main(self) -> None:
        try:
            snap = self._main.autotune_snapshot()
        except Exception:
            snap = {}
        for key, ed in self._edits.items():
            if key in snap and snap[key]:
                ed.setText(str(snap[key]))

    def _values(self) -> dict:
        return {k: e.text().strip() for k, e in self._edits.items()}

    def _on_apply(self) -> None:
        try:
            self._main.autotune_apply(self._values())
            self.append_log("已写回主界面参数")
        except Exception as exc:
            self.append_log(f"!! 写回失败：{exc!r}")

    def _on_start(self) -> None:
        self._on_apply()
        try:
            mode = self._main.autotune_snapshot().get("mode", "tension")
        except Exception:
            mode = "tension"
        loop = "imp" if mode == "impedance" else "tension"
        rounds = self.sp_imp_rounds.value() if loop == "imp" else self.sp_tension_rounds.value()
        try:
            msg = self._main.autotune_start(loop, rounds, self.chk_auto_apply.isChecked())
        except Exception as exc:
            msg = f"!! 启动失败：{exc!r}"
        self.append_log(msg)

    def _on_stop(self) -> None:
        try:
            self.append_log(self._main.autotune_stop())
        except Exception as exc:
            self.append_log(f"!! 停止失败：{exc!r}")

    def append_log(self, text: str) -> None:
        try:
            self.log_view.appendPlainText(time.strftime("%H:%M:%S ") + str(text))
        except Exception:
            pass

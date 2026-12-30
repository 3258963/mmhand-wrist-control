"""示波器曲线选择、暂停、读数和渲染。"""

from __future__ import annotations

import math
import time

import numpy as np
import pyqtgraph as pg
from pyqtgraph import ViewBox
from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import QColorDialog

import wrist.ui.theme as AT
from wrist.ui.plot import BUFFER_SECONDS, PLOT_HZ, peak_decimate


class CurvesMixin:
    def _on_tree_changed(self, item, col):
        if col != 0:
            return
        key = item.data(0, Qt.UserRole)
        if key is None:
            return
        ch = self.channels.get(key)
        if ch is None:
            return
        checked = item.checkState(0) == Qt.Checked
        if self.connected and checked != (ch.curve is not None):
            # 同一次操作的变化合并进 LINK_RATE，不在每次勾选时写磁盘。
            if self._plot_changes == 0 and self.t0 is not None:
                self._plot_change_s = round(time.perf_counter() - self.t0, 6)
            self._plot_changes += 1
        if checked and ch.curve is None:
            ch.curve = self.plot.plot(
                # 非抗锯齿用 Qt 的单像素快速路径，开启抗锯齿时保留原线宽。
                pen=pg.mkPen(ch.color, width=1.2 if pg.getConfigOption("antialias") else 1),
                name=ch.name,
                # 点数由 _update_plot 自己保峰抽稀控制（见 peak_decimate）；
                # 再让 pyqtgraph 自动降采样只会多一遍 O(n) 处理，白花时间。
                downsample=1,
                autoDownsample=False,
            )
        elif not checked and ch.curve is not None:
            self.plot.removeItem(ch.curve)
            ch.curve = None
        # 同一组勾选、预设切换和恢复布局可连发几十次 itemChanged。
        # 只更新曲线对象，数据与量程交给下一拍 plot_timer 合并刷新。
        self._y_follow_at = 0.0
        self._plot_options_changed()

    def _on_tree_double_click(self, item, col) -> None:
        """双击通道项弹出取色器；已有曲线立即换色并刷新图例。"""
        key = item.data(0, Qt.UserRole)
        ch = self.channels.get(key) if key else None
        if ch is None:
            return
        color = QColorDialog.getColor(QColor(ch.color), self, f"选择 {ch.name} 曲线颜色")
        if not color.isValid():
            return
        ch.color = color.name()
        if ch.curve is not None:
            self.plot.removeItem(ch.curve)
            ch.curve = None
            if ch.tree_item.checkState(0) == Qt.Checked:
                ch.curve = self.plot.plot(
                    pen=pg.mkPen(ch.color, width=1.2 if pg.getConfigOption("antialias") else 1),
                    name=ch.name,
                    downsample=1,
                    autoDownsample=False,
                )
                self._update_plot()

    def _set_plot_hz(self, hz) -> None:
        """主图帧率上限：60/75/90（数据源 100Hz，超过 100 没有意义）。

        实测（offscreen，4 条 100Hz 曲线）：17ms→57FPS、13ms→≈70FPS、
        11ms→73FPS；再压到 8ms/5ms 反而掉回 57FPS（和 drain/表格定时器
        抢线程）。所以默认 75，90 只在本机 GUI 线程空闲时才吃得下。
        """
        try:
            hz = int(float(hz))
        except (TypeError, ValueError):
            return
        hz = max(5, min(120, hz))
        self._plot_hz = float(hz)
        self._plot_interval_ms = max(1, int(round(1000.0 / hz)))
        timer = getattr(self, "plot_timer", None)
        if timer is not None:
            timer.setInterval(self._plot_interval_ms)
        self._plot_gate = 0
        if hasattr(self, "_ctrl_status"):
            self._ctrl_status(
                f"主图帧率上限 → {hz} FPS（{self._plot_interval_ms} ms/帧）", log=False
            )

    def _set_plot_aa(self, on: bool) -> None:
        """曲线抗锯齿开关（默认关）。

        代价实测（4 条 100Hz 曲线、原生窗口）：paint 7.5ms → 12.9ms（+72%），
        75FPS 预算 13.3ms 基本被吃光，会掉帧；机器余量大时勾上明显更顺滑。
        pyqtgraph 的抗锯齿是建曲线项时从全局配置取的，所以这里必须重建
        曲线项（顺带 pyqtgraph 会自动维护图例），不能只改视图开关。
        """
        on = bool(on)
        pg.setConfigOptions(antialias=on)
        plot = getattr(self, "plot", None)
        if plot is None:
            return
        plot.setAntialiasing(on)
        for ch in self.channels.values():
            if ch.curve is None:
                continue
            plot.removeItem(ch.curve)
            ch.curve = plot.plot(
                pen=pg.mkPen(ch.color, width=1.2 if pg.getConfigOption("antialias") else 1),
                name=ch.name,
                downsample=1,
                autoDownsample=False,
            )
        self._update_plot()
        if hasattr(self, "_ctrl_status"):
            self._ctrl_status(
                f"曲线抗锯齿：{'开（更顺滑，paint +70%）' if on else '关（省 CPU）'}", log=False
            )

    def _plot_options_changed(self, *_):
        self._plot_dirty = True
        if self.plot_frozen:
            self._paused_dirty = True

    def _plot_tick(self) -> None:
        """绘图节拍：只在有新数据且未暂停时重绘，空闲时零绘制。

        🔒运行优先（可选，默认关）：闭环运行期间隔拍画（60→30FPS），把 GUI
        线程让给控制环。注意这里是"降帧"，所以默认不勾——靠 _adapt_density
        调点数就能同时守住 60FPS 和控制环，不必牺牲帧率。"""
        if self.isMinimized():
            return
        if self.plot_frozen:
            if self._paused_dirty:  # 只响应用户改显示设置，不响应后台进数
                self._update_plot()
            return
        if not getattr(self, "_plot_dirty", False):
            if not getattr(self, "_tension_plot_dirty", False):
                return
            if not any(
                self.channels[key].buf.revision != stamp[0]
                for key, stamp in self._curve_cache.items()
            ):
                return
        if self._run_prio():
            self._plot_gate = getattr(self, "_plot_gate", 0) + 1
            if self._plot_gate % 2:
                return
        self._plot_dirty = self._tension_plot_dirty = False
        self._update_plot()
        self._adapt_density()

    def _target_points(self) -> int:
        """每帧每条曲线最多画多少点（约 N 点/像素，N 由 paint 实测自适应）。"""
        try:
            px = int(self.plot.getViewBox().width()) or self.plot.width()
        except Exception:
            px = 800
        if px <= 0:
            px = 800
        return max(200, int(px * getattr(self, "_pts_per_px", 2.0)))

    def _adapt_density(self) -> None:
        """保帧率、调点数：paint 超预算就降密度，富余就慢慢加回来。

        目标是把帧率"钉"在 PLOT_HZ（默认 60），代价只是曲线精度（每像素
        2→0.25 点），而不是把帧率降到个位数那种肉眼可见的卡。
        """
        ema = getattr(self.plot, "paint_ema_ms", 0.0)
        if ema <= 0.0:
            return
        budget = 1000.0 / max(5.0, getattr(self, "_plot_hz", PLOT_HZ))
        cur = getattr(self, "_pts_per_px", 2.0)
        if ema > budget * 0.55 and cur > 1.0:
            cur = max(1.0, cur * 0.85)  # 超预算：更快地降
        elif ema < budget * 0.30 and cur < 3.0:
            cur = min(3.0, cur * 1.05)  # 富余：慢慢加回去
        self._pts_per_px = cur

    @staticmethod
    def _plot_samples(ch, tail):
        """仅整理绘图副本。乱序帧按时间稳定排序，同刻多个点保留接收顺序。"""
        t, v = ch.buf.series(tail)
        if t.size and (not np.isfinite(t).all() or np.any(t[1:] < t[:-1])):
            idx = np.flatnonzero(np.isfinite(t))
            idx = idx[np.argsort(t[idx], kind="stable")]
            t, v = t[idx], v[idx]
        return t, v

    def _freeze_plot_data(self):
        """锁住屏幕上最后一帧的原始数据，补入可供换窗口、换通道查看的历史。"""
        frozen = {}
        for key, ch in self.channels.items():
            shown = self._hover_series.get(ch.name)
            if not ch.buf.count and shown is None:
                continue
            t, v = self._plot_samples(ch, BUFFER_SECONDS)
            if shown is not None:
                # 已画出的区间只用该帧的副本，避免点暂停前后到达的新数据改变峰值。
                old_t, _, old_v = shown
                if not old_t.size:
                    continue
                cut = t.searchsorted(old_t[0])
                t = np.concatenate((t[:cut], old_t)) if cut else old_t
                v = np.concatenate((v[:cut], old_v)) if cut else old_v
            elif self._plot_end is not None:
                cut = t.searchsorted(self._plot_end, side="right")
                t, v = t[:cut], v[:cut]
            if t.size:
                frozen[key] = t, v
        self._paused_data = frozen

    def _reset_plot_snapshot(self):
        self._paused_data.clear()
        self._curve_cache.clear()
        self._hover_series.clear()
        self._plot_end = None
        self._paused_dirty = False
        self._hide_hover()

    def _update_plot(self) -> None:
        self._plot_frames = getattr(self, "_plot_frames", 0) + 1
        tail = float(self.window_combo.currentText().rstrip("s"))
        frozen = self.plot_frozen
        window_changed = tail != getattr(self, "_plot_tail", None)
        self._plot_tail = tail
        self._paused_dirty = False
        if frozen:
            self._hide_hover()
        else:
            self._plot_end = self._latest_t
        if self.time_axis.origin != self._session_wall_t0:
            self.time_axis.origin = self._session_wall_t0
            self.time_axis.picture = None
            self.time_axis.update()
        previous, hover, visible = self._curve_cache, self._hover_series, self._visible_series
        self._curve_cache = {}
        self._visible_series = {}
        self._series_color = {}
        self._hover_series = {}
        normalize = self.norm_check.isChecked()
        target = self._target_points()
        for key, ch in self.channels.items():
            if ch.curve is None:
                continue
            if frozen:
                data = self._paused_data.get(key)
                if data is None:
                    ch.curve.clear()
                    continue
                t, raw = data
                start = t.searchsorted(t[-1] - tail)
                t, raw = t[start:], raw[start:]
            else:
                # 先读版本，再取副本。若取数期间并发写入，下次至多多画一帧。
                stamp = (ch.buf.revision, ch.curve, tail, normalize, target)
                self._curve_cache[key] = stamp
                if previous.get(key) == stamp:
                    self._hover_series[ch.name] = hover[ch.name]
                    self._visible_series[ch.name] = visible[ch.name]
                    self._series_color[ch.name] = ch.color
                    t = hover[ch.name][0]
                    if t.size and (self._plot_end is None or t[-1] > self._plot_end):
                        self._plot_end = float(t[-1])
                    continue
                t, raw = self._plot_samples(ch, tail)
                if t.size and (self._plot_end is None or t[-1] > self._plot_end):
                    self._plot_end = float(t[-1])
            v = raw
            finite = np.isfinite(raw)
            valid = bool(finite.all())
            if normalize and raw.size and finite.any():
                values = raw if valid else raw[finite]
                vmin, vmax = float(values.min()), float(values.max())
                span = vmax - vmin
                v = (raw - vmin) / span if span > 1e-9 else np.where(finite, 0.0, np.nan)
            # 鼠标始终查未抽稀的样本。高亮点用屏幕纵坐标，读数用原值。
            self._hover_series[ch.name] = (t, v, raw)
            if not frozen and valid and t.size > target:
                t, v = peak_decimate(t, v, target)
            ch.curve.setData(t, v, connect="all" if valid else "finite", skipFiniteCheck=valid)
            self._visible_series[ch.name] = (t, v)
            self._series_color[ch.name] = ch.color
        if frozen:
            self._pause_readout.set_channels(
                (ch.name, ch.color) for ch in self.channels.values() if ch.curve is not None
            )
        self.empty_plot_text.setVisible(
            not any(ch.curve is not None for ch in self.channels.values())
        )
        if self.yauto_check.isChecked():
            self._yauto_on = True
            self._y_auto_follow()
        if (
            self.xauto_check.isChecked()
            and self._plot_end is not None
            and (not frozen or window_changed)
        ):
            # 暂停时允许自由缩放，改样式不能把手动放大的区间拉回最新数据。
            vb = self.plot.getViewBox()
            vb.disableAutoRange(axis=ViewBox.XAxis)
            if self._plot_end > 0.0:
                vb.setXRange(max(0.0, self._plot_end - tail), self._plot_end, padding=0)

    def _on_plot_mouse_moved(self, pos) -> None:
        """实时读数跟随鼠标，暂停读数固定在通道树下。两者均查最接近的原始样本。"""
        if not hasattr(self, "_visible_series") or not hasattr(self, "_hover_tip"):
            return
        vb = self.plot.getPlotItem().vb
        if not vb.sceneBoundingRect().contains(pos):
            self._hide_hover(keep_readout=True)
            return
        mouse_pt = vb.mapSceneToView(pos)
        self.vLine.setPos(mouse_pt.x())
        self.hLine.setPos(mouse_pt.y())
        self.vLine.show()
        self.hLine.show()
        rows = []
        spots = []
        for name, (t, v, raw) in self._hover_series.items():
            if not t.size:
                continue
            # t 已按时间升序：二分定位比 nanargmin 全量扫描快两个数量级。
            idx = int(np.searchsorted(t, mouse_pt.x()))
            if idx >= t.size:
                idx = t.size - 1
            elif idx > 0 and abs(t[idx - 1] - mouse_pt.x()) < abs(t[idx] - mouse_pt.x()):
                idx -= 1
            # 一批包可能共享主机时间，光标靠近哪一个纵坐标就读哪一个点。
            stamp = float(t[idx])
            if (idx and t[idx - 1] == stamp) or (idx + 1 < t.size and t[idx + 1] == stamp):
                left, right = t.searchsorted(stamp), t.searchsorted(stamp, side="right")
                dist = np.abs(v[left:right] - mouse_pt.y())
                dist[~np.isfinite(dist)] = np.inf
                idx = left + int(dist.argmin())
            height = float(v[idx])
            if not math.isfinite(height):
                continue
            color = self._series_color.get(name, "#cccccc")
            rows.append((name, f"{float(raw[idx]):,.2f}", self.time_axis.format_time(stamp)))
            if self.plot_frozen:
                # 空心环保留峰顶和采样点本身，避免实心色块挡住拐点。
                spots.append(
                    {
                        "pos": (stamp, height),
                        "size": 9,
                        "pen": pg.mkPen(color, width=1),
                        "brush": pg.mkBrush(None),
                    }
                )
            else:
                spots.append({"pos": (stamp, height), "brush": pg.mkBrush(color)})
        if spots:
            self._hover_dots.setData(spots)
        else:
            self._hover_dots.clear()
        if not rows:
            self._hide_hover()
            return
        if self.plot_frozen:
            self._pause_cursor_s = mouse_pt.x()
            self.paused_text.setText(f"主图已暂停 · 游标 {self._pause_cursor_s:.3f} s")
            self._pause_readout.set_values({name: (value, stamp) for name, value, stamp in rows})
            return
        head = f"游标 {mouse_pt.x():.3f} s    原值 · 采样时间"
        body = "\n".join(f"{name}   {value}   {stamp}" for name, value, stamp in rows[:10])
        if len(rows) > 10:
            body += f"\n… 还有 {len(rows) - 10} 条"
        self._hover_tip.setText(head + "\n" + body)
        self._hover_tip.adjustSize()
        # 贴鼠标：默认右下，靠边就翻到另一侧
        try:
            at = self.plot.mapFromScene(pos)
            cx, cy = int(at.x()), int(at.y())
        except Exception:
            return
        tw, th = self._hover_tip.width(), self._hover_tip.height()
        x = cx + 14
        y = cy + 14
        if x + tw > self.plot.width() - 4:
            x = cx - tw - 14
        if y + th > self.plot.height() - 4:
            y = cy - th - 14
        self._hover_tip.move(max(2, x), max(2, y))
        self._hover_tip.raise_()
        self._hover_tip.show()

    def _on_plot_range_changed(self, *_):
        # 缩放或平移后，旧游标的像素位置已不再指向原数据。
        if self.plot_frozen and self._pause_cursor_s is not None:
            self._hide_hover()

    def _hide_hover(self, *, keep_readout=False) -> None:
        """移出图区时可以滚动查看刚才的暂停读数。换视图或数据后清除。"""
        tip = getattr(self, "_hover_tip", None)
        if tip is not None:
            tip.hide()
        if self.plot_frozen and hasattr(self, "_pause_readout"):
            if keep_readout and self._pause_cursor_s is not None:
                self.paused_text.setText(f"暂停 · 上次游标 {self._pause_cursor_s:.3f} s")
            else:
                self._pause_cursor_s = None
                self.paused_text.setText("主图已暂停 · 移入曲线查读数")
                self._pause_readout.set_values({})
        dots = getattr(self, "_hover_dots", None)
        if dots is not None:
            dots.clear()
            self.vLine.hide()
            self.hLine.hide()

    def _on_plot_double_click(self, ev) -> bool:
        """双击图区：加一条水平标记线；双击已有标记线（±6px）= 删除它。

        返回 True 表示事件已处理（_TimedPlotWidget 会 accept，不再往下传）。
        """
        vb = self.plot.getPlotItem().vb
        p = ev.position() if hasattr(ev, "position") else ev.pos()
        try:
            scene = self.plot.mapToScene(p.toPoint() if hasattr(p, "toPoint") else p)
        except Exception:
            return False
        if not vb.sceneBoundingRect().contains(scene):
            return False
        view = vb.mapSceneToView(scene)
        for ln in list(getattr(self, "_h_markers", [])):
            try:
                y_scene = vb.mapViewToScene(QPointF(view.x(), ln.value())).y()
            except Exception:
                continue
            if abs(y_scene - scene.y()) <= 6:
                self._remove_h_marker(ln)
                self._ctrl_status(f"标记线已删除（y={ln.value():,.1f}）", log=False)
                return True
        self._add_h_marker(view.y())
        return True

    def _add_h_marker(self, y: float, quiet: bool = False) -> None:
        """在 y 处加一条水平标记线（虚线 + 左侧数值标签）。

        quiet=True 用于从布局存档恢复（不刷控制日志）。
        """
        if len(getattr(self, "_h_markers", [])) >= self._H_MARKER_MAX:
            if not quiet:
                self._ctrl_status(f"标记线最多 {self._H_MARKER_MAX} 条，先双击删掉几条", log=False)
            return
        colors = (AT.T("warn"), AT.T("accent2"), AT.T("good"), AT.T("accent"), AT.T("bad"))
        color = colors[len(self._h_markers) % len(colors)]
        ln = pg.InfiniteLine(
            angle=0,
            pos=float(y),
            movable=False,
            pen=pg.mkPen(color, width=1, style=Qt.DashLine),
            label="{value:,.0f}",
            # 标签放右侧（左端被图例占了），留出文字宽度别被边界裁掉。
            labelOpts={
                "position": 0.90,
                "color": color,
                "fill": pg.mkBrush(30, 30, 30, 170),
                "movable": False,
            },
        )
        ln.setZValue(90)
        self.plot.addItem(ln, ignoreBounds=True)
        self._h_markers.append(ln)
        if not quiet:
            self._ctrl_status(f"已加标记线 y={y:,.1f}（双击它可删除）", log=False)

    def _remove_h_marker(self, ln) -> None:
        try:
            self._h_markers.remove(ln)
        except ValueError:
            pass
        try:
            self.plot.removeItem(ln)
        except Exception:
            pass

    def _clear_h_markers(self) -> None:
        """清掉所有标记线（「清空」按钮与布局恢复前共用）。"""
        for ln in list(getattr(self, "_h_markers", [])):
            self._remove_h_marker(ln)
        self._h_markers = []

    def _on_abstime_toggled(self, checked: bool) -> None:
        self.time_axis.absolute = checked
        self.time_axis.picture = None
        self.time_axis.update()
        self._hide_hover()

    def _apply_y_limits(self) -> None:
        if self._loading_layout:
            return
        lo, hi = self.ymin_spin.value(), self.ymax_spin.value()
        if hi <= lo:
            self._ctrl_status(f"Y 限值无效：上限 {hi} 需大于下限 {lo}", log=False)
            return
        self.yauto_check.setChecked(False)
        self.plot.getViewBox().setYRange(lo, hi, padding=0)

    def _on_yauto_toggled(self, checked: bool) -> None:
        vb = self.plot.getViewBox()
        vb.disableAutoRange(axis=ViewBox.YAxis)
        self._yauto_on = bool(checked)
        self._y_applied = None
        self._y_follow_at = 0.0
        if checked:
            self._y_auto_follow()

    def _y_auto_follow(self) -> None:
        """Y 自适应：带迟滞的慢跟随（≤4Hz），替代 pyqtgraph 的逐帧 autoRange。

        为什么换：autoRange 每帧按可见数据重算，并在 0.02s
        内插值动画到新目标；目标每帧都在变 → 动画永远追不上，整条曲线上下
        "呼吸"。同一段正弦 + 1‰ 噪声的 4 s 里，可见 Y 跨度在 294~1098
        之间来回跳（273%，48 个不同值），肉眼就是"一直在抖、很难看"。

        新策略：
          · 目标 = 可见曲线 min/max + 8% 余量；
          · 数据出界 → 立刻扩；当前跨度 > 目标 1.4 倍 → 才收（防抖）；
          · 最多 4Hz 更新一次，且不做动画（padding=0）。
        """
        if not getattr(self, "_visible_series", None):
            return
        applied = getattr(self, "_y_applied", None)
        now = time.monotonic()
        # 首次（还没有应用过范围）不受节流限制，否则刚勾上通道时量程会停在旧值
        if applied is not None and now - getattr(self, "_y_follow_at", 0.0) < 0.25:
            return
        vmin, vmax = math.inf, -math.inf
        for _t, v in self._visible_series.values():
            if v is None or not len(v):
                continue
            try:
                lo = float(np.nanmin(v))
                hi = float(np.nanmax(v))
            except (ValueError, TypeError):
                continue
            if math.isfinite(lo) and math.isfinite(hi):
                vmin = min(vmin, lo)
                vmax = max(vmax, hi)
        if not (math.isfinite(vmin) and math.isfinite(vmax)) or vmax <= vmin:
            return
        pad = (vmax - vmin) * 0.08
        tgt = (vmin - pad, vmax + pad)
        applied = getattr(self, "_y_applied", None)
        if applied is not None:
            cur_lo, cur_hi = applied
            outside = tgt[0] < cur_lo or tgt[1] > cur_hi
            too_wide = (cur_hi - cur_lo) > (tgt[1] - tgt[0]) * 1.4
            if not (outside or too_wide):
                return
        self._y_applied = tgt
        self._y_follow_at = now
        self.plot.getViewBox().setYRange(tgt[0], tgt[1], padding=0)

    def _run_prio(self) -> bool:
        """运行优先生效中=闭环运行 ∧ 勾选（GUI 降档让路控制环）。"""
        chk = getattr(self, "runprio_check", None)
        return bool(self.cl_enabled and chk is not None and chk.isChecked())

    def _apply_run_prio(self) -> None:
        """把「🔒运行优先」落到各 GUI 定时器（60Hz ↔ 30Hz 一档切换）。

        默认不勾（全 60Hz）；勾上后闭环运行期间整体降到 30Hz，把 GUI 线程
        余量让给 100Hz 控制环，停环自动恢复 60Hz。
        数据链不受影响（缓冲/CSV/守卫全量照旧，只降显示刷新率）。
        """
        prio = self._run_prio()
        table_ms = 33 if prio else 16  # 30Hz / 60Hz
        win_ms = 33 if prio else 16  # 30Hz / 60Hz
        timer = getattr(self, "table_timer", None)
        if timer is not None:
            timer.setInterval(table_ms)
        for w in (getattr(self, "rt_window", None), getattr(self, "watch_window", None)):
            t = getattr(w, "_timer", None)
            if t is not None:
                t.setInterval(win_ms)
        self._plot_gate = 0

    def _toggle_pause(self) -> None:
        self._hide_hover()
        if not self.plot_frozen:
            if not any(t.size for t, _, _ in self._hover_series.values()):
                self._update_plot()
            self._freeze_plot_data()
            self.plot_frozen = True
        else:
            self.plot_frozen = False
            self._paused_data.clear()
            self._y_follow_at = 0.0
        self.pause_btn.setText("恢复曲线" if self.plot_frozen else "暂停曲线")
        self.paused_text.setVisible(self.plot_frozen)
        self._pause_readout.setVisible(self.plot_frozen)
        self.legend.setVisible(not self.plot_frozen)
        self._update_plot()

    def _clear_buffers(self) -> None:
        """「清空」：清曲线数据 + 清双击加的标记线。"""
        for ch in self.channels.values():
            ch.buf.clear()
        self._clear_h_markers()
        self._reset_plot_snapshot()
        self._update_plot()

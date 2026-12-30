"""张力卡片的小型趋势图。"""

from PySide6 import QtCore, QtGui
from PySide6 import QtWidgets as W

CARD_LINE = "#232d3c"  # 卡片描边


class Sparkline(W.QWidget):
    """单色迷你走势：折线 + 底部渐隐填充。"""

    def __init__(self, color, parent=None):
        super().__init__(parent)
        self._color = color
        self._data = []
        self._image = None
        self.setMinimumHeight(42)

    def set_data(self, values):
        data = list(values)[-240:]
        if data != self._data:
            self._image = None
            self._data = data
            self.update()

    def paintEvent(self, event):
        # 父卡片的数字或状态变化也可能触发 paint。尺寸、主题和数据未变时复用图像。
        scale = self.devicePixelRatioF()
        key = (self.width(), self.height(), scale, self._color)
        if self._image is None or key != self._image_key:
            image = QtGui.QPixmap(self.size() * scale)
            image.setDevicePixelRatio(scale)
            image.fill(QtCore.Qt.GlobalColor.transparent)
            with QtGui.QPainter(image) as painter:
                self._draw(painter)
            self._image, self._image_key = image, key
        with QtGui.QPainter(self) as painter:
            painter.drawPixmap(0, 0, self._image)

    def _draw(self, painter):
        width, height = self.width(), self.height()
        data = self._data
        if len(data) < 2:
            painter.setPen(QtGui.QPen(QtGui.QColor(CARD_LINE), 1, QtCore.Qt.PenStyle.DashLine))
            painter.drawLine(4, height // 2, width - 4, height // 2)
            return
        lo, hi = min(data), max(data)
        if lo == hi:
            lo, hi = lo - 1, hi + 1
        top, bottom = 4, height - 4
        span_x, span_y = width - 8, bottom - top

        def point(i, v):
            return QtCore.QPointF(
                4 + span_x * i / (len(data) - 1), bottom - span_y * (v - lo) / (hi - lo)
            )

        points = [point(i, v) for i, v in enumerate(data)]
        base = bottom + 3
        color = QtGui.QColor(self._color)
        fill = QtGui.QLinearGradient(0, top, 0, base)
        fill.setColorAt(0.0, QtGui.QColor(color.red(), color.green(), color.blue(), 70))
        fill.setColorAt(1.0, QtGui.QColor(color.red(), color.green(), color.blue(), 0))
        # 每个横向像素只填一条竖线，避免大幅起伏时对整个多边形反复扫描。
        # 折线仍含全部 240 个原始显示点，尖峰不会因填充插值而丢失。
        columns = []
        for x in range(span_x):
            pos = (x + 0.5) * (len(points) - 1) / span_x
            i = int(pos)
            y = points[i].y() + (points[i + 1].y() - points[i].y()) * (pos - i)
            columns.append(QtCore.QLineF(4 + x, y, 4 + x, base))
        painter.setPen(QtGui.QPen(QtGui.QBrush(fill), 1))
        painter.drawLines(columns)
        pen = QtGui.QPen(color, 1)
        pen.setCosmetic(True)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        painter.setPen(pen)
        painter.drawPolyline(QtGui.QPolygonF(points))

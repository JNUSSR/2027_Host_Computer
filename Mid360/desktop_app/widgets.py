"""Native Qt plotting surfaces for 2D maps and quality history."""

import base64
from collections import deque
import math
import struct

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF, QTransform
from PySide6.QtWidgets import QWidget


class MapCanvas(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(360, 300)
        self.points = QPolygonF()
        self.bounds = None
        self.view_bounds = None
        self.cloud_points = QPolygonF()
        self.trace = []
        self.pose = None
        self.valid = False
        self.frame = "本次运行局部坐标系 · cm"
        self.center = QPointF(0, 0)
        self.scale_cm = 1.0
        self.drag = None
        self.auto_fit = True

    def set_map(self, preview):
        values = struct.iter_unpack("<ff", base64.b64decode(preview["points_f32_b64"]))
        self.points = QPolygonF([QPointF(x * 100, y * 100) for x, y in values])
        self.bounds = [value * 100 for value in preview["bounds_m"]]
        self.view_bounds = [value * 100 for value in preview.get("view_bounds_m", preview["bounds_m"])]
        self.fit()

    def clear_map(self):
        self.points = QPolygonF()
        self.bounds = None
        self.view_bounds = None
        self.cloud_points = QPolygonF()
        self.fit()

    def fit(self):
        coordinates = [(x, y) for x, y, _ in self.trace]
        if self.bounds:
            x0, y0, x1, y1 = self.view_bounds or self.bounds
            coordinates += [(x0, y0), (x1, y1)]
        elif self.cloud_points:
            cloud = self.cloud_points.boundingRect()
            coordinates += [(cloud.left(), cloud.top()), (cloud.right(), cloud.bottom())]
        if self.pose:
            coordinates.append((self.pose["x_cm"], self.pose["y_cm"]))
        if coordinates:
            xs, ys = zip(*coordinates)
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            self.center = QPointF((x0 + x1) / 2, (y0 + y1) / 2)
            self.scale_cm = min(max(50, self.width() - 100) / max(200, x1 - x0),
                                max(50, self.height() - 100) / max(200, y1 - y0))
        else:
            self.center = QPointF()
            self.scale_cm = min(self.width(), self.height()) / 800
        self.auto_fit = True
        self.update()

    def set_telemetry(self, pose, trace, frame, valid):
        self.pose, self.trace, self.frame, self.valid = pose, trace, frame, valid
        if self.auto_fit:
            self.fit()
        self.update()

    def world_transform(self):
        transform = QTransform()
        transform.translate(self.width() / 2, self.height() / 2)
        transform.scale(self.scale_cm, -self.scale_cm)
        transform.translate(-self.center.x(), -self.center.y())
        return transform

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#f8fafb"))
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        transform = self.world_transform()
        inverse, _ = transform.inverted()
        visible = inverse.mapRect(QRectF(self.rect()))
        target = 90 / max(self.scale_cm, 1e-6)
        step = 10 ** math.floor(math.log10(max(1, target)))
        if target / step > 5:
            step *= 5
        elif target / step > 2:
            step *= 2
        painter.setPen(QPen(QColor("#e1e8ec"), 1))
        start_x = math.floor(visible.left() / step) * step
        start_y = math.floor(visible.top() / step) * step
        for index in range(min(200, int(visible.width() / step) + 2)):
            x = start_x + index * step
            a, b = transform.map(QPointF(x, visible.top())), transform.map(QPointF(x, visible.bottom()))
            painter.drawLine(a, b)
        for index in range(min(200, int(visible.height() / step) + 2)):
            y = start_y + index * step
            painter.drawLine(transform.map(QPointF(visible.left(), y)),
                             transform.map(QPointF(visible.right(), y)))
        painter.setPen(QPen(QColor("#a2b4be"), 1.5))
        origin = transform.map(QPointF())
        painter.drawLine(QPointF(origin.x() - 8, origin.y()), QPointF(origin.x() + 8, origin.y()))
        painter.drawLine(QPointF(origin.x(), origin.y() - 8), QPointF(origin.x(), origin.y() + 8))
        painter.setPen(QPen(QColor("#708a98"), 1.4))
        if self.points:
            painter.drawPoints(transform.map(self.points))
        if self.cloud_points:
            painter.setPen(QPen(QColor("#b6c6c8" if self.valid else "#c6cacc"), 1.3))
            painter.drawPoints(transform.map(self.cloud_points))
        if self.trace:
            path = QPainterPath()
            for index, (x, y, _) in enumerate(self.trace):
                point = transform.map(QPointF(x, y))
                path.moveTo(point) if index == 0 else path.lineTo(point)
            painter.setPen(QPen(QColor("#098c7b" if self.valid else "#a1a8ad"), 2))
            painter.drawPath(path)
        if self.pose:
            center = transform.map(QPointF(self.pose["x_cm"], self.pose["y_cm"]))
            angle = math.radians(-self.pose["yaw_deg"])
            arrow = QPolygonF()
            for x, y in [(16, 0), (-10, -9), (-6, 0), (-10, 9)]:
                arrow.append(QPointF(center.x() + x * math.cos(angle) - y * math.sin(angle),
                                     center.y() + x * math.sin(angle) + y * math.cos(angle)))
            painter.setPen(QPen(QColor("white"), 2))
            painter.setBrush(QColor("#087d6f" if self.valid else "#929ca4"))
            painter.drawPolygon(arrow)
        painter.setPen(QColor("#425767"))
        painter.drawText(QRectF(16, 12, self.width() - 32, 30), self.frame)
        if not self.pose:
            painter.setPen(QColor("#91a0aa"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "等待定位数据")
        y = self.height() - 24
        length = step * self.scale_cm
        painter.setPen(QPen(QColor("#425767"), 2))
        painter.drawLine(QPointF(20, y), QPointF(20 + length, y))
        painter.drawText(QPointF(20, y - 8), f"{step:.2f} cm     +X →   +Y ↑")

    def wheelEvent(self, event):
        before = self.world_transform().inverted()[0].map(event.position())
        self.scale_cm = max(0.001, min(100, self.scale_cm * (1.18 if event.angleDelta().y() > 0 else 1 / 1.18)))
        after = self.world_transform().inverted()[0].map(event.position())
        self.center += before - after
        self.auto_fit = False
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.drag = event.position()
            self.auto_fit = False

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            delta = event.position() - self.drag
            self.center += QPointF(-delta.x() / self.scale_cm, delta.y() / self.scale_cm)
            self.drag = event.position()
            self.update()

    def mouseReleaseEvent(self, event):
        self.drag = None

    def resizeEvent(self, event):
        if self.auto_fit:
            self.fit()


class QualityPlot(QWidget):
    def __init__(self, title, color, parent=None):
        super().__init__(parent)
        self.title, self.color = title, QColor(color)
        self.samples = deque(maxlen=180)
        self.setMinimumHeight(110)

    def add(self, value):
        self.samples.append(value if isinstance(value, (int, float)) and math.isfinite(value) else None)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor("#ffffff"))
        painter.setPen(QColor("#516674"))
        painter.drawText(12, 20, self.title)
        values = [value for value in self.samples if value is not None]
        latest = self.samples[-1] if self.samples else None
        painter.drawText(12, 40, f"{latest:.2f}" if latest is not None else "不可用")
        if not values:
            return
        lo, hi = min(values), max(values)
        span = max(hi - lo, abs(hi) * .1, .01)
        path, connected = QPainterPath(), False
        for index, value in enumerate(self.samples):
            if value is None:
                connected = False
                continue
            point = QPointF(12 + index / 179 * max(1, self.width() - 24),
                            self.height() - 12 - (value - lo) / span * max(1, self.height() - 65))
            path.lineTo(point) if connected else path.moveTo(point)
            connected = True
        painter.setPen(QPen(self.color, 1.8))
        painter.drawPath(path)

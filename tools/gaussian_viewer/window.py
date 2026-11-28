"""Qt viewport for images returned by the Gaussian camera."""

from PyQt5.QtCore import QEvent, QPoint, QRect, Qt, pyqtSignal
from PyQt5.QtGui import QImage, QKeySequence, QPainter
from PyQt5.QtWidgets import QHBoxLayout, QLabel, QPushButton, QShortcut, QVBoxLayout, QWidget


class _ImageViewport(QWidget):
    orbit = pyqtSignal(float, float)
    pan = pyqtSignal(float, float)
    zoom = pyqtSignal(float)
    interaction_started = pyqtSignal()
    interaction_finished = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setMinimumSize(320, 240)
        self._image = QImage()
        self._drag = None

    def set_image(self, rgb, width, height):
        if width <= 0 or height <= 0 or len(rgb) != width * height * 3:
            raise ValueError('Invalid RGB image dimensions')
        # Keep Qt's image independent of the transport's pixel buffer.
        self._image = QImage(rgb, width, height, width * 3, QImage.Format_RGB888).copy()
        self.update()

    def clear_image(self):
        self._image = QImage()
        self.update()

    def _image_rect(self):
        if self._image.isNull():
            return self.rect()
        size = self._image.size().scaled(self.size(), Qt.KeepAspectRatio)
        origin = QPoint((self.width() - size.width()) // 2,
                        (self.height() - size.height()) // 2)
        return QRect(origin, size)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), Qt.black)
        if not self._image.isNull():
            painter.setRenderHint(QPainter.SmoothPixmapTransform)
            painter.drawImage(self._image_rect(), self._image)
        painter.end()

    def mousePressEvent(self, event):
        if event.button() not in (Qt.LeftButton, Qt.MiddleButton, Qt.RightButton):
            return super().mousePressEvent(event)
        if self._drag is None:
            area = self._image_rect()
            self._drag = (event.button(), event.localPos(), area.width(), area.height())
            self.interaction_started.emit()
        event.accept()

    def _move_drag(self, position):
        button, previous, width, height = self._drag
        self._drag = (button, position, width, height)
        delta = position - previous
        if delta.isNull() or width <= 0 or height <= 0:
            return
        movement = self.orbit if button == Qt.LeftButton else self.pan
        movement.emit(delta.x() / width, delta.y() / height)

    def mouseMoveEvent(self, event):
        if self._drag is None:
            return super().mouseMoveEvent(event)
        self._move_drag(event.localPos())
        event.accept()

    def _finish_drag(self):
        self._drag = None
        self.interaction_finished.emit()

    def mouseReleaseEvent(self, event):
        if self._drag is None or event.button() != self._drag[0]:
            return super().mouseReleaseEvent(event)
        # A release can arrive at a new position after compressed move events.
        self._move_drag(event.localPos())
        self._finish_drag()
        event.accept()

    def event(self, event):
        if event.type() == QEvent.UngrabMouse and self._drag is not None:
            self._finish_drag()
        return super().event(event)

    def wheelEvent(self, event):
        delta = event.angleDelta().y() or event.pixelDelta().y()
        if not delta:
            return super().wheelEvent(event)
        self.zoom.emit(delta / 120.0)
        self.interaction_finished.emit()
        event.accept()


class ViewerWindow(QWidget):
    reset_requested = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setWindowTitle('LivoAtlas Gaussian Viewer')
        self.resize(860, 720)
        self.viewport = _ImageViewport()
        self.orbit = self.viewport.orbit
        self.pan = self.viewport.pan
        self.zoom = self.viewport.zoom
        self.interaction_started = self.viewport.interaction_started
        self.interaction_finished = self.viewport.interaction_finished

        self._status = QLabel('Waiting for camera')
        self._status.setTextFormat(Qt.PlainText)
        self._status.setWordWrap(True)
        reset = QPushButton('Reset')
        reset.clicked.connect(self.reset_requested.emit)
        shortcut = QShortcut(QKeySequence(Qt.Key_R), self)
        shortcut.activated.connect(self.reset_requested.emit)

        footer = QHBoxLayout()
        footer.addWidget(self._status, 1)
        footer.addWidget(reset)
        layout = QVBoxLayout(self)
        layout.addWidget(self.viewport, 1)
        layout.addLayout(footer)
        layout.addWidget(QLabel('Left drag orbit · Middle/right drag pan · Wheel zoom · R reset'))

    def set_image(self, rgb, width, height):
        self.viewport.set_image(rgb, width, height)

    def clear_image(self):
        self.viewport.clear_image()

    def set_status(self, text):
        self._status.setText(text)

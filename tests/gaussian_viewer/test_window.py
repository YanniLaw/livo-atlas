import os
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

try:
    from PyQt5.QtCore import QPoint, QPointF, Qt
    from PyQt5.QtGui import QMouseEvent, QWheelEvent
    from PyQt5.QtTest import QSignalSpy, QTest
    from PyQt5.QtWidgets import QApplication, QLabel, QPushButton
except ImportError as error:
    raise unittest.SkipTest('PyQt5 is required for the viewport event tests') from error

from tools.gaussian_viewer.window import ViewerWindow


class ViewerWindowTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.window = ViewerWindow()
        self.window.resize(560, 420)
        self.window.show()
        self.app.processEvents()
        self.addCleanup(self.window.close)

    def test_qt_image_preserves_aspect_and_copies_pixels(self):
        pixels = bytearray((100, 80, 60) * 512)
        self.window.set_image(pixels, 64, 8)
        pixels[:] = bytes(len(pixels))
        image = self.window.viewport.grab().toImage()
        x, y = image.width() // 2, image.height() // 2
        self.assertEqual(image.pixelColor(x, y).getRgb()[:3], (100, 80, 60))
        self.assertEqual(image.pixelColor(x, 0).getRgb()[:3], (0, 0, 0))
        self.window.clear_image()
        image = self.window.viewport.grab().toImage()
        self.assertEqual(image.pixelColor(x, y).getRgb()[:3], (0, 0, 0))

    def test_mouse_drag_sends_normalized_delta_and_final_release(self):
        canvas = self.window.viewport
        self.window.set_image(bytes(64 * 8 * 3), 64, 8)
        start = QPoint(canvas.width() // 2, canvas.height() // 2)
        step = QPoint(canvas.width() // 8, canvas.width() // 32)
        finish = start + step
        orbit = QSignalSpy(self.window.orbit)
        pan = QSignalSpy(self.window.pan)
        started = QSignalSpy(self.window.interaction_started)
        done = QSignalSpy(self.window.interaction_finished)

        for index, button in enumerate((Qt.LeftButton, Qt.MiddleButton, Qt.RightButton)):
            QTest.mousePress(canvas, button, pos=start)
            self.assertEqual(len(started), index + 1)
            self.assertEqual(len(done), index)
            QApplication.sendEvent(canvas, QMouseEvent(
                QMouseEvent.MouseMove, QPointF(finish), Qt.NoButton, button, Qt.NoModifier))
            QTest.mouseRelease(canvas, button, pos=finish + QPoint(8, 0))

        self.assertEqual(len(done), 3)
        self.assertEqual(len(orbit), 2)
        self.assertEqual(len(pan), 4)
        self.assertAlmostEqual(orbit[0][0], step.x() / canvas.width())
        self.assertAlmostEqual(orbit[0][1], step.y() / round(canvas.width() / 8))
        self.assertAlmostEqual(orbit[1][0], 8 / canvas.width())
        self.assertEqual(list(pan[0]), list(orbit[0]))
        self.assertEqual(list(pan[2]), list(orbit[0]))

    def test_wheel_reset_and_status(self):
        canvas = self.window.viewport
        zoom = QSignalSpy(self.window.zoom)
        reset = QSignalSpy(self.window.reset_requested)
        finished = QSignalSpy(self.window.interaction_finished)
        event = QWheelEvent(QPointF(50, 50), QPointF(50, 50), QPoint(), QPoint(0, 120),
                            Qt.NoButton, Qt.NoModifier, Qt.NoScrollPhase, False)
        QApplication.sendEvent(canvas, event)
        self.assertEqual(list(zoom[0]), [1.0])
        self.assertEqual(len(finished), 1)
        QTest.mouseClick(self.window.findChild(QPushButton), Qt.LeftButton)
        self.assertEqual(len(reset), 1)
        QTest.keyClick(canvas, Qt.Key_R)
        self.assertEqual(len(reset), 2)
        self.window.set_status('Map 8 · Pose 2 · Request 17')
        self.assertTrue(any('Pose 2' in label.text()
                            for label in self.window.findChildren(QLabel)))


if __name__ == '__main__':
    unittest.main()

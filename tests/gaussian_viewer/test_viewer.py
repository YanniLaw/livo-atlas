from collections import deque
from types import SimpleNamespace
import unittest

import numpy as np

try:
    from PyQt5.QtWidgets import QApplication
except ImportError as error:
    raise unittest.SkipTest('PyQt5 is required for the viewer tests') from error


class Transport:
    def __init__(self):
        self.messages = deque()
        self.requests = []
        self.closed = 0

    def bind(self, receive_trajectory, receive_reply):
        self.receive_trajectory = receive_trajectory
        self.receive_reply = receive_reply

    def ok(self):
        return not self.closed

    def poll(self):
        if self.messages:
            callback, message = self.messages.popleft()
            callback(message)

    def has_subscriber(self):
        return True

    def publish(self, request, calibration):
        self.requests.append(request)

    def close(self):
        self.closed += 1


class ViewerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.application = QApplication.instance() or QApplication([])

    def setUp(self):
        from tools.gaussian_viewer.__main__ import Viewer

        self.transport = Transport()
        calibration = SimpleNamespace(
            width=8, height=6, K=np.eye(3), body_from_camera=np.eye(4))
        self.viewer = Viewer(self.transport, calibration)
        self.addCleanup(self.viewer.stop)

    def test_poll_delivers_trajectory_and_displays_matched_reply(self):
        pose = SimpleNamespace(position=SimpleNamespace(x=1., y=2., z=3.),
                               orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))
        trajectory = SimpleNamespace(
            READY=0, status=0, producer_id='producer', revision=1, pose_version=0,
            keyframes=[SimpleNamespace(id=7, pose=pose)])
        self.transport.messages.append((self.transport.receive_trajectory, trajectory))
        self.viewer._tick()
        request, = self.transport.requests
        self.assertEqual(self.viewer.controller.anchor_id, 7)
        np.testing.assert_array_equal(request.parent_from_camera[:3, 3], [1., 2., 3.])

        rgb = bytes([100, 50, 25]) * 48
        image = SimpleNamespace(width=8, height=6, step=24, encoding='rgb8', data=bytearray(rgb))
        reply = SimpleNamespace(
            request_id=request.request_id, width=8, height=6, map_sequence=2, pose_version=0,
            parent_frame='odom', submap_ids=[0], image=image)
        self.transport.messages.append((self.transport.receive_reply, reply))
        self.viewer._tick()
        self.assertEqual(self.viewer.controller.latest_frame.rgb, rgb)
        self.assertEqual(len(self.transport.requests), 1)

    def test_stop_releases_transport_once(self):
        self.viewer.stop()
        self.viewer.stop()
        self.assertEqual(self.transport.closed, 1)
        self.assertFalse(self.viewer._timer.isActive())

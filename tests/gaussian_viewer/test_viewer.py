from collections import deque
from types import SimpleNamespace
import unittest
from unittest.mock import patch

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

    def bind(self, receive_trajectory, receive_reply, receive_expiry):
        self.receive_trajectory = receive_trajectory
        self.receive_reply = receive_reply
        self.receive_expiry = receive_expiry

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

    def test_tick_uses_latest_expiry_for_an_early_retry(self):
        self.viewer.controller.update_trajectory('producer', 1, 0, {7: np.eye(4)})
        self.viewer.controller.finish_interaction()
        with patch('tools.gaussian_viewer.__main__.time.monotonic', return_value=2.):
            self.viewer._tick()
        final, = self.transport.requests
        self.transport.receive_expiry(SimpleNamespace(
            request_id=final.request_id, pose_version=final.pose_version))
        self.transport.receive_expiry(SimpleNamespace(
            request_id=final.request_id - 1, pose_version=final.pose_version))

        with patch('tools.gaussian_viewer.__main__.time.monotonic', return_value=2.25):
            self.viewer._tick()

        _, retry = self.transport.requests
        self.assertEqual(retry.retry_of, final.request_id)

    def test_valid_reply_takes_priority_over_expiry_in_the_same_tick(self):
        self.viewer.controller.update_trajectory('producer', 1, 0, {7: np.eye(4)})
        self.viewer.controller.finish_interaction()
        with patch('tools.gaussian_viewer.__main__.time.monotonic', return_value=2.):
            self.viewer._tick()
        final, = self.transport.requests
        expiry = SimpleNamespace(request_id=final.request_id, pose_version=final.pose_version)
        reply = SimpleNamespace(
            request_id=final.request_id, pose_version=final.pose_version, map_sequence=1,
            parent_frame='odom', width=8, height=6, submap_ids=[],
            image=SimpleNamespace(width=0, height=0, data=b''))
        self.transport.receive_expiry(expiry)
        self.transport.receive_reply(reply)

        with patch('tools.gaussian_viewer.__main__.time.monotonic', return_value=2.25):
            self.viewer._tick()

        self.assertEqual(self.viewer.controller.latest_frame.request_id, final.request_id)
        self.assertEqual(len(self.transport.requests), 1)

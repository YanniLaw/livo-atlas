import math
from types import SimpleNamespace
import unittest

import numpy as np

from tools.gaussian_viewer import messages


def geometry_pose(position=(0., 0., 0.), orientation=(0., 0., 0., 1.)):
    return SimpleNamespace(
        position=SimpleNamespace(**dict(zip('xyz', position))),
        orientation=SimpleNamespace(**dict(zip('xyzw', orientation))))


class ViewerMessagesTest(unittest.TestCase):
    def test_pose_matrix_normalizes_rounding_and_preserves_translation(self):
        component = math.sqrt(.5) * (1. + 1e-7)
        pose = geometry_pose((2., -3., 4.), (0., 0., component, component))

        transform = messages.pose_matrix(pose)

        self.assertEqual(transform.dtype, np.float64)
        np.testing.assert_allclose(transform, [[0., -1., 0., 2.],
                                               [1., 0., 0., -3.],
                                               [0., 0., 1., 4.],
                                               [0., 0., 0., 1.]], atol=1e-14)

    def test_pose_matrix_rejects_nonfinite_and_nonunit_poses(self):
        cases = [
            geometry_pose(orientation=(0., 0., 0., 0.)),
            geometry_pose(orientation=(0., 0., 0., 1. + 1e-6)),
            geometry_pose(orientation=(float('nan'), 0., 0., 1.)),
            geometry_pose(position=(0., float('inf'), 0.)),
        ]
        for pose in cases:
            with self.subTest(pose=pose), self.assertRaisesRegex(ValueError, 'trajectory pose'):
                messages.pose_matrix(pose)

    def test_fill_request_serializes_row_major_intrinsics_and_position(self):
        transform = np.eye(4)
        transform[:3, 3] = [1.25, -2.5, 3.75]
        request = SimpleNamespace(request_id=12, parent_frame='map', parent_from_camera=transform)
        calibration = SimpleNamespace(width=640, height=512,
                                      K=np.array([[400, 0, 320], [0, 401, 256], [0, 0, 1]]))
        message = SimpleNamespace(parent_from_camera=geometry_pose())

        self.assertIs(messages.fill_request(message, request, calibration), message)

        self.assertEqual((message.request_id, message.parent_frame), (12, 'map'))
        self.assertEqual((message.width, message.height), (640, 512))
        self.assertEqual(message.k, [400., 0., 320., 0., 401., 256., 0., 0., 1.])
        self.assertTrue(all(type(value) is float for value in message.k))
        point = message.parent_from_camera.position
        self.assertEqual((point.x, point.y, point.z), (1.25, -2.5, 3.75))

    def test_fill_request_handles_exact_and_near_half_turns(self):
        axes = ([1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [-.3, .8, -.4])
        calibration = SimpleNamespace(width=8, height=6, K=np.eye(3))
        for axis in axes:
            unit = np.asarray(axis) / np.linalg.norm(axis)
            for angle in (math.pi, math.pi - 1e-8, -.5):
                with self.subTest(axis=axis, angle=angle):
                    expected = np.r_[math.sin(angle / 2.) * unit, math.cos(angle / 2.)]
                    pose = geometry_pose(orientation=expected)
                    transform = messages.pose_matrix(pose)
                    request = SimpleNamespace(request_id=1, parent_frame='odom', parent_from_camera=transform)
                    message = SimpleNamespace(parent_from_camera=geometry_pose())

                    messages.fill_request(message, request, calibration)

                    rotation = message.parent_from_camera.orientation
                    actual = np.array([rotation.x, rotation.y, rotation.z, rotation.w])
                    if actual.dot(expected) < 0.:
                        actual *= -1.
                    np.testing.assert_allclose(actual, expected, atol=1e-14, rtol=0.)

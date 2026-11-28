import tempfile
import unittest
from pathlib import Path

import numpy as np

from tools.gaussian_viewer.camera import OrbitCamera, load_calibration


class OrbitCameraTest(unittest.TestCase):
    def test_orbit_keeps_focus_on_optical_axis(self):
        camera = OrbitCamera(4.0)
        np.testing.assert_array_equal(camera.parent_from_camera(np.eye(4)), np.eye(4))

        camera.orbit(.15, -.08)
        pose = camera.parent_from_camera(np.eye(4))

        self.assertFalse(np.allclose(pose, np.eye(4)))
        np.testing.assert_allclose(pose[:3, 3] + 4.0 * pose[:3, 2], [0, 0, 4])
        self.assertLess(pose[0, 3], 0)
        self.assertGreater(pose[1, 3], 0)

    def test_pan_moves_in_current_image_axes(self):
        camera = OrbitCamera(4.0)
        camera.orbit(.14, .11)
        before = camera.parent_from_camera(np.eye(4))

        camera.pan(.3, -.2, .6, .8)
        after = camera.parent_from_camera(np.eye(4))

        np.testing.assert_allclose(after[:3, :3], before[:3, :3])
        np.testing.assert_allclose(after[:3, 3] - before[:3, 3],
                                   before[:3, :3] @ [-2., 1., 0.])

    def test_zoom_approaches_focus_and_clamps_both_ends(self):
        camera = OrbitCamera(4.0)
        camera.zoom(1)
        pose = camera.parent_from_camera(np.eye(4))
        self.assertGreater(pose[2, 3], 0)

        camera.zoom(10000)
        closest = camera.parent_from_camera(np.eye(4))
        camera.zoom(10000)
        np.testing.assert_array_equal(camera.parent_from_camera(np.eye(4)), closest)
        self.assertLess(closest[2, 3], 4.)

        camera.zoom(-10000)
        farthest = camera.parent_from_camera(np.eye(4))
        camera.zoom(-10000)
        np.testing.assert_array_equal(camera.parent_from_camera(np.eye(4)), farthest)
        self.assertLess(farthest[2, 3], 0.)

    def test_anchor_rebind_preserves_local_view_and_reset_restores_anchor(self):
        camera = OrbitCamera(3.0)
        camera.orbit(.2, -.05)
        camera.pan(-.08, .04, .7, .9)
        camera.zoom(2)
        old_anchor = np.eye(4)
        old_anchor[:3, 3] = [2., 3., 7.]
        new_anchor = np.array([[0., -1., 0., 5.], [1., 0., 0., 2.],
                               [0., 0., 1., 6.], [0., 0., 0., 1.]])

        old_camera = camera.parent_from_camera(old_anchor)
        new_camera = camera.parent_from_camera(new_anchor)
        np.testing.assert_allclose(np.linalg.solve(old_anchor, old_camera),
                                   np.linalg.solve(new_anchor, new_camera))

        camera.reset()
        np.testing.assert_array_equal(camera.parent_from_camera(new_anchor), new_anchor)

    def test_pitch_stays_away_from_pole(self):
        camera = OrbitCamera()
        camera.orbit(0, 1000)
        low = camera.parent_from_camera(np.eye(4))
        camera.orbit(0, -1000)
        high = camera.parent_from_camera(np.eye(4))
        self.assertGreater(low[2, 2], 0.)
        self.assertGreater(high[2, 2], 0.)
        self.assertGreater(low[1, 2], 0.)
        self.assertLess(high[1, 2], 0.)


class ViewerCalibrationTest(unittest.TestCase):
    CALIBRATION = """%YAML:1.0
---
schema_version: 1
calibration_id: "0"
camera:
   model: Pinhole
   width: 1280
   height: 1024
   scale: "0.5"
   fx: "1000"
   fy: "1200"
   cx: "625"
   cy: "510"
   distortion: ["0.01", "0", "0", "0"]
imu_from_lidar:
   rotation: ["1", "0", "0", "0", "1", "0", "0", "0", "1"]
   translation: ["1", "-2", "3"]
camera_from_lidar:
   rotation: ["0", "-0.99999", "0", "1.000002", "0", "0", "0", "0", "1"]
   translation: ["2", "3", "-1"]
"""

    def load(self, text):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "dataset.yml"
            path.write_text(text, encoding="utf-8")
            return load_calibration(path)

    def test_centered_scaled_intrinsics_and_projected_camera_extrinsic(self):
        calibration = self.load(self.CALIBRATION)

        self.assertEqual((calibration.width, calibration.height), (640, 512))
        np.testing.assert_array_equal(calibration.K,
                                      [[500., 0., 319.5], [0., 600., 255.5], [0., 0., 1.]])
        np.testing.assert_allclose(calibration.body_from_camera,
                                   [[0., 1., 0., -2.], [-1., 0., 0., 0.],
                                    [0., 0., 1., 4.], [0., 0., 0., 1.]])

    def test_rejects_invalid_camera_calibration(self):
        substitutions = [
            ('schema_version: 1', 'schema_version: 2'),
            ('model: Pinhole', 'model: EquidistantCamera'),
            ('scale: "0.5"', 'scale: "1"'),
            ('fx: "1000"', 'fx: "nan"'),
            ('"-0.99999"', '"0.99999"'),
        ]
        for old, new in substitutions:
            with self.subTest(old=old):
                with self.assertRaises(ValueError):
                    self.load(self.CALIBRATION.replace(old, new))


if __name__ == "__main__":
    unittest.main()

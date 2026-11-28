from types import SimpleNamespace
import unittest

import numpy as np

import gaussian_coverage_selection as selection


def camera(width=640, height=512):
    return SimpleNamespace(
        width=width, height=height, camera_from_parent=np.eye(4),
        K=np.array([[500., 0., (width - 1) / 2], [0., 500., (height - 1) / 2], [0., 0., 1.]]),
    )


def block(means, scale=.04, logit=2., parent_from_submap=None):
    means = np.asarray(means, dtype=np.float64)
    parameters = {
        'means': means,
        'log_scales': np.full(means.shape, np.log(scale)),
        'opacity_logits': np.full(len(means), logit),
    }
    pose = np.eye(4) if parent_from_submap is None else parent_from_submap
    return parameters, pose


class GaussianCoverageSelectionTest(unittest.TestCase):
    def test_sketch_sampling_is_deterministic_and_bounded(self):
        x = np.arange(1_500)
        blocks = {3: block(np.column_stack((x, np.zeros_like(x), np.ones_like(x))))}
        first = selection.build_sketches(blocks)[3]
        repeated = selection.build_sketches(blocks)[3]
        self.assertEqual(first.means.shape, (1_024, 3))
        self.assertTrue(np.all(np.diff(first.means[:, 0]) > 0))
        np.testing.assert_array_equal(first.means, repeated.means)

    def test_second_block_adds_coverage_instead_of_repeating_first(self):
        masks = {
            1: np.array([[True, True, True, False]]),
            2: np.array([[True, True, False, False]]),
            3: np.array([[False, False, False, True]]),
        }
        self.assertEqual(selection.choose_complementary_pair(masks, [2, 1, 3]), (1, 3))

    def test_ties_use_baseline_then_id(self):
        masks = {
            1: np.array([[True, False]]),
            2: np.array([[False, True]]),
            5: np.array([[True, False]]),
        }
        self.assertEqual(selection.choose_complementary_pair(masks, [5, 2]), (2, 5))
        self.assertEqual(selection.choose_complementary_pair(masks, []), (1, 2))

    def test_no_block_fills_empty_or_redundant_selection(self):
        dark = np.zeros((2, 2), dtype=bool)
        lit = np.ones((2, 2), dtype=bool)
        self.assertEqual(selection.choose_complementary_pair({1: dark, 2: dark}, [1, 2]), ())
        self.assertEqual(selection.choose_complementary_pair({1: lit, 2: lit}, [2, 1]), (2,))

    def test_projection_uses_binding_and_clips_behind_and_out_of_view(self):
        pose = np.eye(4)
        pose[:3, 3] = [0., 0., 2.]
        sketches = selection.build_sketches({
            0: block([[0., 0., 0.]], parent_from_submap=pose),
            1: block([[0., 0., -2.], [1.e30, 0., .02], [0., 0., 1.e11]]),
        })
        visible = selection.project_coverage(sketches[0], camera())
        hidden = selection.project_coverage(sketches[1], camera())
        self.assertEqual(visible.shape, (51, 64))
        self.assertTrue(visible[25, 32])
        self.assertEqual(np.count_nonzero(hidden), 0)
        self.assertEqual(selection.select_coverage_pair(sketches, camera(), [1, 0]), (0,))

    def test_footprint_depends_on_scale_and_opacity(self):
        sketches = selection.build_sketches({
            0: block([[0., 0., 2.]], scale=.02),
            1: block([[0., 0., 2.]], scale=.10),
            2: block([[0., 0., 2.]], scale=.10, logit=-100.),
        })
        small, large, faint = [selection.project_coverage(item, camera()) for item in sketches.values()]
        self.assertGreater(np.count_nonzero(large), np.count_nonzero(small))
        self.assertFalse(np.any(faint))

    def test_small_portrait_and_invalid_camera_are_bounded(self):
        sketches = selection.build_sketches({0: block([[0., 0., 2.]])})
        portrait = selection.project_coverage(sketches[0], camera(width=16, height=128))
        self.assertEqual(portrait.shape, (64, 8))
        bad_camera = camera()
        bad_camera.K[0, 0] = float('inf')
        with self.assertRaises(ValueError):
            selection.project_coverage(sketches[0], bad_camera)
        with self.assertRaises(ValueError):
            selection.build_sketches({0: block([[float('nan'), 0., 2.]])})


if __name__ == '__main__':
    unittest.main()

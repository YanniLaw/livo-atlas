import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

from joint_fixtures import make_snapshot, rigid_update
import render_gaussian_view as view
from state_fixtures import pose


class RenderGaussianViewTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.directory, self.keyframes = make_snapshot(self.root)
        rigid_update(self.directory, self.keyframes)
        self.camera = self.root / 'camera.json'
        self.calibration = dict(schema=1, width=8, height=6,
                                K=[10, 0, 3.5, 0, 11, 2.5, 0, 0, 1],
                                camera_from_parent=pose(1, 2, 3, True).ravel().tolist(),
                                parent_frame='map', pose_version='1')
        self.camera.write_text(json.dumps(self.calibration))

    def _arguments(self, output):
        return SimpleNamespace(map_directory=self.directory, keyframes=self.keyframes,
                               camera=self.camera, selector_executable=self.root / 'selector',
                               output=output)

    def test_camera_matches_the_sealed_parent_and_pose_version(self):
        scene = view.load_scene(self.directory, self.keyframes)
        camera = view.load_camera(self.camera, scene.snapshot)
        self.assertEqual((camera.width, camera.height), (8, 6))
        self.assertEqual(camera.parent_frame, 'map')
        np.testing.assert_array_equal(camera.K, np.array(self.calibration['K']).reshape(3, 3))
        np.testing.assert_array_equal(camera.camera_from_parent, pose(1, 2, 3, True))

        for change in (dict(parent_frame='odom'), dict(pose_version='0'),
                       dict(pose_version='01'), dict(pose_version=1)):
            with self.subTest(change=change):
                self.camera.write_text(json.dumps(dict(self.calibration, **change)))
                with self.assertRaises(ValueError):
                    view.load_camera(self.camera, scene.snapshot)

    def test_camera_rejects_out_of_budget_or_non_pinhole_geometry(self):
        scene = view.load_scene(self.directory, self.keyframes)
        bad_pose = list(self.calibration['camera_from_parent'])
        bad_pose[4] = -1
        malformed = (dict(width=True), dict(width=1001, height=1000),
                     dict(K=[0, 0, 3.5, 0, 11, 2.5, 0, 0, 1]),
                     dict(K=[10, .2, 3.5, 0, 11, 2.5, 0, 0, 1]),
                     dict(K=[10, 0, float('nan'), 0, 11, 2.5, 0, 0, 1]),
                     dict(camera_from_parent=bad_pose), dict(keyframe_id='0'),
                     dict(schema=True))
        for change in malformed:
            with self.subTest(change=change):
                self.camera.write_text(json.dumps(dict(self.calibration, **change)))
                with self.assertRaises(ValueError):
                    view.load_camera(self.camera, scene.snapshot)

        self.camera.write_text(json.dumps(self.calibration)[:-1] + ', "width": 8}')
        with self.assertRaises(ValueError):
            view.load_camera(self.camera, scene.snapshot)

    def test_empty_view_publishes_report_without_cuda_import(self):
        output = self.root / 'empty'
        arguments = self._arguments(output)
        import_guard = '''import importlib.abc, os, sys
from unittest import mock
class RejectCudaModules(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in ('torch', 'gsplat'):
            raise AssertionError('Empty view imported a CUDA dependency: ' + fullname)
sys.meta_path.insert(0, RejectCudaModules())
os.umask(0o022)
import render_gaussian_view as view
with mock.patch.object(view, 'rank_candidates', return_value=[]):
    sys.exit(view.main(sys.argv[1:]))
'''
        command = [sys.executable, '-c', import_guard]
        for key, value in vars(arguments).items():
            command += ['--' + key.replace('_', '-'), str(value)]
        result = subprocess.run(command, text=True, capture_output=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual({path.name for path in output.iterdir()}, {'report.json'})
        self.assertEqual(output.stat().st_mode & 0o777, 0o700)
        report = json.loads((output / 'report.json').read_text())
        self.assertEqual(report['status'], 'passed')
        self.assertEqual(report['coverage_status'], 'no_candidates')
        self.assertEqual(report['covered_pixels'], 0)
        self.assertEqual(report['selected_ids'], [])

    def test_selected_sources_use_final_binding_in_the_free_camera_frame(self):
        scene = view.load_scene(self.directory, self.keyframes)
        camera = view.load_camera(self.camera, scene.snapshot)
        ranked = [dict(submap_id=str(submap), candidate_pixels=pixels,
                       distance=1., projection_uncertain=0)
                  for submap, pixels in ((2, 48), (0, 40), (1, 12))]

        def render(blocks, K, width, height, device):
            self.assertEqual([submap for submap, _, _ in blocks], [0, 2])
            self.assertEqual((width, height), (8, 6))
            self.assertIs(device, mock.sentinel.device)
            np.testing.assert_array_equal(K, camera.K)
            for (submap, parameters, transform), expected_xy in zip(
                    blocks, [(-9, 2), (-9, 6)]):
                np.testing.assert_array_equal(transform[:3, :3], pose(rotated=True)[:3, :3])
                np.testing.assert_array_equal(transform[:3, 3], [*expected_xy, 3])
                self.assertEqual(len(parameters['means']), 2, submap)
            return dict(rgb=np.zeros((height, width, 3), dtype=np.float32),
                        alpha=np.full((height, width), .5, dtype=np.float32),
                        depth_m=np.full((height, width), 2, dtype=np.float32),
                        gaussian_count=4, gaussian_counts={'0': 2, '2': 2},
                        gpu_peak_allocated_bytes=0, gpu_peak_reserved_bytes=0,
                        K_gsplat=K.copy(), timings={})

        with mock.patch.object(view, 'rank_candidates', return_value=ranked):
            report, result = view.render_view(scene, camera, None, mock.sentinel.device, renderer=render)
        self.assertEqual(report['selected_ids'], ['0', '2'])
        self.assertEqual(report['coverage_status'], 'rendered')
        self.assertEqual(report['covered_pixels'], 48)
        self.assertEqual(result['depth_m'][0, 0], 2)

    def test_rejects_existing_output_and_descendants_of_snapshot_inputs(self):
        existing = self.root / 'existing'
        existing.mkdir()
        sentinel = existing / 'sentinel'
        sentinel.write_text('keep')
        for output in (existing, self.directory / 'output', self.keyframes / 'output'):
            with self.subTest(output=output), self.assertRaises((ValueError, FileExistsError)):
                view.run(self._arguments(output))
        self.assertEqual(sentinel.read_text(), 'keep')
        self.assertFalse((self.directory / 'output').exists())
        self.assertFalse((self.keyframes / 'output').exists())

    def test_snapshot_mutation_during_selection_prevents_report_publication(self):
        output = self.root / 'changed'

        def mutate(*args):
            (self.keyframes / 'dataset.yml').write_text('changed: true\n')
            return []

        with mock.patch.object(view, 'rank_candidates', side_effect=mutate), \
                self.assertRaisesRegex(ValueError, 'Snapshot source changed'):
            view.run(self._arguments(output))
        self.assertFalse((output / 'report.json').exists())

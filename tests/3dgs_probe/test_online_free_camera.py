import copy
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np
import torch

import gaussian_state
from online_protocol import encode_message
from state_fixtures import make_state, pose
from submap_worker import GaussianSubmapWorker


_SESSION = 'a' * 32
_CAPABILITY = 'free_camera_v1'


def source(submap=0, content_job=1, asset=0, translation=0):
    return dict(submap_id=str(submap), source_generation='1',
                content_job_id=str(content_job), asset_id=str(asset),
                gaussian_count=1, parent_from_submap=pose(translation).ravel().tolist())


def request(sources, *, job=1, sequence=1, version=0):
    return dict(schema=2, type='free_camera', session_id=_SESSION, job_id=str(job),
                request_id=str(job), map_sequence=str(sequence), pose_version=str(version),
                parent_frame='map' if version else 'odom', width=8, height=6,
                K=[4, 0, 3.5, 0, 4, 2.5, 0, 0, 1],
                camera_from_parent=pose().ravel().tolist(), sources=sources)


def control(kind, job, version=0, **fields):
    return dict(schema=2, type=kind, session_id=_SESSION, job_id=str(job),
                generation='1', pose_version=str(version), **fields)


def render(blocks, K, width, height, device):
    return dict(rgb=np.full((height, width, 3), .5, dtype=np.float32),
                alpha=np.full((height, width), .5, dtype=np.float32),
                gaussian_count=sum(len(block[1]['means']) for block in blocks),
                gpu_peak_allocated_bytes=16, timings=dict(render_seconds=.012))


class FreeCameraProtocolTest(unittest.TestCase):
    def test_capability_is_independent_and_must_follow_existing_capabilities(self):
        hello = dict(schema=2, type='hello', session_id=_SESSION,
                     state_directory='/tmp/test-free-camera/states')
        for capabilities in ([_CAPABILITY], ['joint_render_v1', _CAPABILITY]):
            self.assertTrue(encode_message(dict(hello, capabilities=capabilities), b''))
        for capabilities in ([], [_CAPABILITY, 'joint_render_v1'], [_CAPABILITY] * 2):
            with self.assertRaises(ValueError):
                encode_message(dict(hello, capabilities=capabilities), b'')

    def test_request_geometry_and_source_order_are_bounded(self):
        header = request([source(), source(1, 2, 1)])
        self.assertTrue(encode_message(header, b''))
        bad_geometry = [dict(width=True), dict(width=1001, height=1001),
                        dict(pose_version='1'), dict(K=[0.0] * 9),
                        dict(K=[1.e100, 0, 3.5, 0, 4, 2.5, 0, 0, 1]),
                        dict(K=[1.e-100, 0, 3.5, 0, 4, 2.5, 0, 0, 1]),
                        dict(camera_from_parent=[0.0] * 16),
                        dict(map_sequence='01'), dict(generation='1')]
        bad_sources = [[source(1), source(0, 2, 1)], [source(), source(1)],
                       [source(asset=1), source(1, 2, 1)],
                       [source(i, i + 1, i + 1) for i in range(33)]]
        for change in bad_geometry + [dict(sources=values) for values in bad_sources]:
            with self.assertRaises(ValueError):
                encode_message(dict(header, **change), b'')
        with self.assertRaises(ValueError):
            encode_message(header, b'unexpected')

    def test_reply_requires_consistent_coverage_sizes_and_selected_ids(self):
        header = request([source()])
        for key in ('K', 'camera_from_parent', 'sources'):
            del header[key]
        header.update(type='free_camera_ok', selected_ids=['0'], gaussian_count=1,
                      covered_pixels=48, selection_seconds=0, render_seconds=0,
                      gpu_peak_allocated_bytes='0')
        self.assertTrue(encode_message(header, bytes(144)))
        for change in (dict(selected_ids=['0', '0']), dict(gaussian_count=0),
                       dict(covered_pixels=49), dict(selection_seconds=-1)):
            with self.assertRaises(ValueError):
                encode_message(dict(header, **change), bytes(144))
        empty = dict(header, selected_ids=[], gaussian_count=0, covered_pixels=0)
        self.assertTrue(encode_message(empty, b''))
        for invalid, body in ((header, b''), (empty, bytes(144)),
                              (dict(empty, gaussian_count=1), b'')):
            with self.assertRaises(ValueError):
                encode_message(invalid, body)
        for key in ('selected_ids', 'gaussian_count', 'covered_pixels', 'selection_seconds',
                    'render_seconds', 'gpu_peak_allocated_bytes'):
            del header[key]
        self.assertTrue(encode_message(dict(header, type='free_camera_error', message='x' * 1024), b''))
        with self.assertRaises(ValueError):
            encode_message(dict(header, type='free_camera_error', message='x' * 1025), b'')


class OnlineFreeCameraTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.model = SimpleNamespace(parameters=None, candidate_pending=False, views=[],
                                     device=mock.sentinel.device, options=None, decide=mock.Mock(),
                                     capture_state=mock.Mock(), origin_ids=mock.Mock(), frame_ids=[0])
        self.model.origin_ids.numel.return_value = 1
        self.actor = GaussianSubmapWorker(_SESSION, Path(temporary.name) / 'states',
                                         self.model, {}, free_camera_enabled=True)

    def accept(self, job, submap=0):
        state = make_state(count=1)
        state.metadata['submap_id'] = str(submap)
        confirmation = control('decision', job, submap_id=str(submap), operation='view', action='accept')
        self.actor.pending = dict(request=confirmation, operation='view', target=copy.deepcopy(state.metadata))
        self.model.capture_state.return_value = state
        self.actor.handle(confirmation, b'')

    def acknowledge(self, job, sequence, version=0, assets=()):
        self.actor.handle(control('map_committed', job, version, map_sequence=str(sequence),
                                  asset_ids=list(assets)), b'')

    def test_selected_checkpoint_cache_survives_rebinding_and_rejects_old_version(self):
        self.accept(1)
        self.actor.handle(control('checkpoint', 2, submap_id='0', source_generation='1',
                                  content_job_id='1', asset_id='1'), b'')
        self.acknowledge(3, 1, assets=('1',))
        self.accept(4, submap=1)
        self.acknowledge(5, 2, assets=('1',))
        moved = source(asset=1, translation=.8)
        selected_sources = [moved, source(1, 4, translation=-.8)]
        asset = self.actor.directory / '1'
        expected = gaussian_state.read_state(asset).parameters

        with mock.patch('online_free_camera.infer_blocks', side_effect=render) as raster, \
                mock.patch.object(gaussian_state, '_open_file', wraps=gaussian_state._open_file) as opened:
            first, pixels = self.actor.handle(request(selected_sources, job=6, sequence=2), b'')
            self.assertEqual(first['selected_ids'], ['0', '1'])
            self.assertEqual(first['covered_pixels'], 48)
            self.assertEqual(first['gaussian_count'], 2)
            self.assertEqual(pixels, bytes([128]) * 144)
            first_blocks = raster.call_args.args[0]
            for name, parameters in expected.items():
                np.testing.assert_array_equal(first_blocks[0][1][name], parameters)
            np.testing.assert_array_equal(first_blocks[0][2], pose(.8))
            np.testing.assert_array_equal(first_blocks[1][2], pose(-.8))
            self.acknowledge(7, 3, version=1, assets=('1',))
            rebound_sources = [source(asset=1, translation=.9), selected_sources[1]]
            second, _ = self.actor.handle(request(rebound_sources, job=8, sequence=3, version=1), b'')
            self.assertEqual((second['pose_version'], second['map_sequence']), ('1', '3'))
            np.testing.assert_array_equal(raster.call_args.args[0][0][2], pose(.9))
            with self.assertRaisesRegex(ValueError, 'acknowledged'):
                self.actor.handle(request(selected_sources, job=9, sequence=3, version=0), b'')
            self.assertEqual(raster.call_count, 2)
        archives = [Path(call.args[0]) for call in opened.call_args_list
                    if Path(call.args[0]).suffix == '.npz']
        self.assertEqual(archives, [asset / 'gaussians.npz'])
        self.assertEqual(self.model.decide.call_count, 2)

    def test_uncached_corrupt_checkpoint_is_rejected_before_rendering(self):
        self.accept(1)
        self.actor.handle(control('checkpoint', 2, submap_id='0', source_generation='1',
                                  content_job_id='1', asset_id='1'), b'')
        self.acknowledge(3, 1, assets=('1',))
        archive = self.actor.directory / '1' / 'gaussians.npz'
        damaged = bytearray(archive.read_bytes())
        damaged[-1] ^= 1
        archive.write_bytes(damaged)

        with mock.patch('online_free_camera.infer_blocks') as raster:
            with self.assertRaisesRegex(ValueError, 'digest'):
                self.actor.handle(request([source(asset=1)], job=4), b'')
            raster.assert_not_called()
        self.assertFalse(self.actor.free_camera_parameters)

    def test_empty_view_and_oom_do_not_disable_training_worker(self):
        self.accept(1)
        self.acknowledge(2, 1)
        with mock.patch('online_free_camera.infer_blocks', side_effect=torch.cuda.OutOfMemoryError('test OOM')):
            empty, pixels = self.actor.handle(request([], job=3), b'')
            self.assertEqual((empty['selected_ids'], empty['gaussian_count'], pixels), ([], 0, b''))
            failed, pixels = self.actor.handle(request([source()], job=4), b'')
            self.assertEqual((failed['type'], pixels), ('free_camera_error', b''))
            self.assertIn('test OOM', failed['message'])
        self.assertFalse(self.actor.failed)

    def test_stale_content_does_not_enter_renderer(self):
        self.accept(1)
        self.acknowledge(2, 1)
        with mock.patch('online_free_camera.infer_blocks') as raster:
            with self.assertRaisesRegex(ValueError, 'content'):
                self.actor.handle(request([source(content_job=2)], job=3), b'')
            raster.assert_not_called()

    def test_unprojectable_camera_has_a_recoverable_error(self):
        self.accept(1)
        self.acknowledge(2, 1)
        header = request([source(translation=1.7e308)], job=3)
        header['camera_from_parent'] = pose(1.7e308).ravel().tolist()
        with mock.patch('online_free_camera.infer_blocks', side_effect=render) as raster:
            failed, pixels = self.actor.handle(header, b'')
            self.assertEqual((failed['type'], pixels), ('free_camera_error', b''))
            raster.assert_not_called()
            succeeded, pixels = self.actor.handle(request([source()], job=4), b'')
            self.assertEqual((succeeded['type'], len(pixels)), ('free_camera_ok', 144))
        self.assertFalse(self.actor.failed)

    def test_renderer_math_error_is_recoverable(self):
        self.accept(1)
        self.acknowledge(2, 1)
        with mock.patch('online_free_camera.infer_blocks', side_effect=ValueError('invalid footprint')):
            failed, pixels = self.actor.handle(request([source()], job=3), b'')
        self.assertEqual((failed['type'], pixels), ('free_camera_error', b''))
        self.assertIn('invalid footprint', failed['message'])
        self.assertFalse(self.actor.failed)

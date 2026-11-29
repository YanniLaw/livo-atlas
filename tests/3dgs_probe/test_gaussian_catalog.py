import builtins
from contextlib import ExitStack, contextmanager
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest import mock

import numpy as np
import yaml

from gaussian_catalog import load_submap, open_catalog
from joint_fixtures import make_snapshot, pose, rigid_update, transform


@contextmanager
def _track_payload_opens():
    paths = []

    def track(real_open):
        def open_file(file, *args, **kwargs):
            if not isinstance(file, int):
                path = Path(os.fsdecode(file))
                if path.suffix == '.npz':
                    paths.append(path)
            return real_open(file, *args, **kwargs)
        return open_file

    with ExitStack() as stack:
        for module in (builtins, io, os):
            stack.enter_context(mock.patch.object(module, 'open', track(module.open)))
        yield paths


class GaussianCatalogTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory, self.keyframes = make_snapshot(Path(temporary.name), blocks=2)

    def edit(self, filename, change):
        path = self.directory / filename
        data = json.loads(path.read_text())
        change(data)
        path.write_text(json.dumps(data))

    def finish_with_failure(self, asset_ids, **fields):
        reason = 'Gaussian worker error: storage_error'
        self.edit('finalization.json', lambda data: data.update(
            status='failed', reason=reason, asset_ids=asset_ids, eligible_submap_ids=[],
            eligible=0, target_valid=0, eligible_set_frozen=0, durable=0, worker_stopped=0,
            **fields))
        self.edit('status.json', lambda data: data.update(
            status='failed', reason=reason, ready=0, preview='', pose_version='1',
            last_confirmed_map_sequence='1', last_confirmed_pose_version='1'))

    def test_open_reads_metadata_and_load_reads_only_selected_payloads(self):
        rigid_update(self.directory, self.keyframes)
        with _track_payload_opens() as opens:
            catalog = open_catalog(self.directory, self.keyframes)
            self.assertEqual(opens, [])
            self.assertEqual(catalog.session_id, 'a' * 32)
            self.assertEqual(catalog.map_sequence, 1)
            self.assertEqual(catalog.pose_version, 1)
            self.assertEqual(catalog.parent_frame, 'map')
            self.assertEqual(catalog.frame_count, 4)
            self.assertEqual(catalog.status, 'succeeded')
            self.assertEqual(catalog.reason, '')
            self.assertEqual([(row.submap_id, row.asset_id) for row in catalog.submaps],
                             [(0, 1), (1, 2)])

            entry, state = load_submap(catalog, 1)
            self.assertEqual(set(opens), {self.directory / 'states/2/gaussians.npz',
                                          self.directory / 'states/2/observations.npz'})

        self.assertEqual((entry.submap_id, entry.asset_id, entry.source_pose_version), (1, 2, 0))
        np.testing.assert_array_equal(np.asarray(entry.parent_from_submap).reshape(4, 4),
                                      pose(2, 10))
        self.assertEqual(tuple(entry.trained_frame_ids), (2, 3))
        self.assertEqual(entry.gaussian_count, 2)
        np.testing.assert_array_equal(state.parameters['means'], [[0, 0, 4], [1, 0, 4]])
        self.assertTrue(state.parameters['means'].flags.owndata)
        self.assertTrue(state.views[0]['rgb'].flags.owndata)

    def test_failed_catalog_uses_recorded_prefix_and_membership_revision(self):
        rigid_update(self.directory, self.keyframes)

        def make_uncheckpointed(data):
            active = data['entries'][1]
            for key in ('asset', 'asset_source', 'asset_trained_frame_ids',
                        'asset_gaussian_count', 'asset_current'):
                del active[key]
            active.update(submap_state='active', membership_revision='2', volatile=1)
            for key in ('binding', 'content_source'):
                active[key].update(submap_state='active', membership_revision='2')

        self.edit('map.json', make_uncheckpointed)
        shutil.rmtree(self.directory / 'states/2')
        self.finish_with_failure(['1'], dirty=1)

        # The continuing archive seals group 1, adds a group and advances the pose history.
        records = self.keyframes / 'online_submaps/records'
        active = yaml.safe_load((records / '1/3.yml').read_text())
        (records / '1/2.yml').write_text(yaml.safe_dump(dict(
            active, membership_revision='2', state='active')))
        (records / '2').mkdir()
        (records / '2/1.yml').write_text(yaml.safe_dump(dict(
            schema_version=1, id='2', membership_revision='1', state='active',
            anchor_keyframe_id='4', keyframe_ids=['4'], support_keyframe_ids=[])))
        frame = self.keyframes / 'frames/4'
        frame.mkdir()
        (frame / 'frame.yml').write_text(yaml.safe_dump(dict(
            id='4', odom_from_body=transform(pose(4)))))
        pose_records = self.keyframes / 'online_submaps/poses'
        later = yaml.safe_load((pose_records / '1.yml').read_text())
        later.update(version='2', base_version='1', frame_count='5',
                     optimized_frame_count='5', tail_anchor_keyframe_id='4',
                     poses=[dict(id=str(i), map_from_body=transform(pose(i, 20))) for i in range(5)])
        (pose_records / '2.yml').write_text(yaml.safe_dump(later))

        catalog = open_catalog(self.directory, self.keyframes)
        self.assertEqual((catalog.status, catalog.reason), ('failed', 'Gaussian worker error: storage_error'))
        self.assertEqual((catalog.map_sequence, catalog.pose_version, catalog.frame_count), (1, 1, 4))
        self.assertEqual([(row.submap_id, row.asset_id) for row in catalog.submaps], [(0, 1)])
        entry, _ = load_submap(catalog, 0)
        np.testing.assert_array_equal(np.asarray(entry.parent_from_submap).reshape(4, 4),
                                      pose(0, 10))
        with self.assertRaises((ValueError, OSError)):
            load_submap(catalog, 1)

    def test_failed_catalog_excludes_assets_with_stale_canonical_poses(self):
        rigid_update(self.directory, self.keyframes)
        pose_file = self.keyframes / 'online_submaps/poses/1.yml'
        history = yaml.safe_load(pose_file.read_text())
        history['poses'][3]['map_from_body'] = transform(pose(3.25, 10))
        pose_file.write_text(yaml.safe_dump(history))
        self.edit('map.json', lambda data: data['entries'][1].update(
            availability='needs_rebuild', reason='pose_changed', asset_current=0))
        self.finish_with_failure(['1', '2'], current=1, needs_rebuild=1)

        catalog = open_catalog(self.directory, self.keyframes)
        self.assertEqual([(row.submap_id, row.asset_id) for row in catalog.submaps], [(0, 1)])
        with self.assertRaises((ValueError, OSError)):
            load_submap(catalog, 1)

    def test_failed_catalog_loads_the_current_asset_behind_a_volatile_confirmation(self):
        rigid_update(self.directory, self.keyframes)

        def confirm_replacement(data):
            row = data['entries'][1]
            row['content'].update(source_generation='2', content_job_id='3')
            row['binding'].update(generation='2')
            row['content_source'].update(row['binding'])
            row.update(binding_job_id='3', volatile=1, trained_frame_ids=['3'], gaussian_count=1)

        self.edit('map.json', confirm_replacement)
        self.finish_with_failure(['1', '2'], dirty=1)

        catalog = open_catalog(self.directory, self.keyframes)
        entry, state = load_submap(catalog, 1)
        self.assertEqual((entry.asset_id, entry.source_pose_version, entry.gaussian_count), (2, 0, 2))
        self.assertEqual(tuple(entry.trained_frame_ids), (2, 3))
        self.assertEqual([view['keyframe_id'] for view in state.views], [2, 3])

    def test_failed_catalog_rejects_unacknowledged_or_mismatched_identity(self):
        rigid_update(self.directory, self.keyframes)
        self.finish_with_failure(['1', '2'])
        self.assertEqual(len(open_catalog(self.directory, self.keyframes).submaps), 2)
        for filename, key, value in (
            ('map.json', 'map_sequence', '2'),
            ('status.json', 'last_confirmed_map_sequence', '0'),
            ('status.json', 'last_confirmed_pose_version', '0'),
            ('finalization.json', 'asset_ids', ['1']),
        ):
            with self.subTest(filename=filename, key=key):
                path = self.directory / filename
                original = path.read_bytes()
                self.edit(filename, lambda data: data.update({key: value}))
                try:
                    with self.assertRaises((ValueError, OSError)):
                        open_catalog(self.directory, self.keyframes)
                finally:
                    path.write_bytes(original)

    def test_failed_catalog_rejects_a_mismatched_current_count(self):
        rigid_update(self.directory, self.keyframes)
        self.finish_with_failure(['1', '2'])
        self.assertEqual(len(open_catalog(self.directory, self.keyframes).submaps), 2)
        self.edit('finalization.json', lambda data: data.update(current=1))

        with self.assertRaises((ValueError, OSError)):
            open_catalog(self.directory, self.keyframes)

    def test_failed_catalog_ignores_a_partial_unreferenced_asset(self):
        rigid_update(self.directory, self.keyframes)
        self.finish_with_failure(['1', '2'])
        abandoned = self.directory / 'states/3'
        abandoned.mkdir()
        (abandoned / 'gaussians.npz').write_bytes(b'partial checkpoint')

        with _track_payload_opens() as opens:
            catalog = open_catalog(self.directory, self.keyframes)
            self.assertEqual(opens, [])
        self.assertEqual([(row.submap_id, row.asset_id) for row in catalog.submaps],
                         [(0, 1), (1, 2)])
        self.assertEqual(load_submap(catalog, 1)[0].asset_id, 2)

    def test_payload_corruption_is_rejected_only_when_its_submap_is_loaded(self):
        archive = self.directory / 'states/2/gaussians.npz'
        payload = bytearray(archive.read_bytes())
        payload[-1] ^= 1
        archive.write_bytes(payload)

        catalog = open_catalog(self.directory, self.keyframes)
        self.assertEqual(load_submap(catalog, 0)[0].asset_id, 1)
        with self.assertRaisesRegex(ValueError, '(?i)digest'):
            load_submap(catalog, 1)

    def test_load_rejects_a_replaced_selected_manifest(self):
        catalog = open_catalog(self.directory, self.keyframes)
        manifest = self.directory / 'states/2/manifest.json'
        original = manifest.read_bytes()
        self.assertIn(b'"test"', original)
        manifest.write_bytes(original.replace(b'"test"', b'"xxxx"', 1))

        with self.assertRaises((ValueError, OSError)):
            load_submap(catalog, 1)

    def test_load_rejects_a_newer_coherent_map_than_the_open_catalog(self):
        catalog = open_catalog(self.directory, self.keyframes)
        for filename in ('map.json', 'finalization.json'):
            self.edit(filename, lambda data: data.update(map_sequence='2'))
        self.assertEqual(open_catalog(self.directory, self.keyframes).map_sequence, 2)

        with _track_payload_opens() as opens:
            with self.assertRaises((ValueError, OSError)):
                load_submap(catalog, 0)
            self.assertEqual(opens, [])

    def test_cli_returns_json_for_directory_and_selected_submap(self):
        tool = Path(__file__).resolve().parents[2] / 'tools/3dgs_probe/gaussian_catalog.py'
        guard = '''import importlib.abc, pathlib, runpy, sys
class BlockOptionalDependencies(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in ('PIL', 'torch', 'gsplat'):
            raise AssertionError('Catalog imported an optional dependency: ' + fullname)
sys.meta_path.insert(0, BlockOptionalDependencies())
sys.argv.pop(0)
sys.path.insert(0, str(pathlib.Path(sys.argv[0]).parent))
runpy.run_path(sys.argv[0], run_name='__main__')
'''
        command = [sys.executable, '-c', guard, str(tool), '--map-directory', str(self.directory),
                   '--keyframes', str(self.keyframes)]

        def read_inputs():
            return {path: path.read_bytes() for root in (self.directory, self.keyframes)
                    for path in root.rglob('*') if path.is_file()}

        inputs = read_inputs()
        catalog = subprocess.run(command, text=True, capture_output=True, timeout=20)
        self.assertEqual(catalog.returncode, 0, catalog.stderr)
        report = json.loads(catalog.stdout)
        self.assertEqual((report['map_sequence'], report['status']), ('1', 'succeeded'))
        self.assertEqual([(row['submap_id'], row['asset_id']) for row in report['submaps']],
                         [('0', '1'), ('1', '2')])
        self.assertNotIn('loaded_submap', report)
        selection = subprocess.run(command + ['--submap-id', '1'], text=True,
                                   capture_output=True, timeout=20)
        self.assertEqual(selection.returncode, 0, selection.stderr)
        self.assertEqual(json.loads(selection.stdout)['loaded_submap'], report['submaps'][1])
        missing = subprocess.run(command + ['--submap-id', '2'], text=True,
                                 capture_output=True, timeout=20)
        self.assertNotEqual(missing.returncode, 0)
        self.assertEqual(missing.stdout, '')
        self.assertEqual(read_inputs(), inputs)


if __name__ == '__main__':
    unittest.main()

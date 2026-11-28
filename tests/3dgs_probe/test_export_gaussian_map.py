import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np
import yaml

from export_gaussian_map import run
from gaussian_state import read_state, write_state
from joint_fixtures import make_snapshot, rigid_update, transform
from state_fixtures import pose


PLY_FIELDS = (
    'x', 'y', 'z', 'nx', 'ny', 'nz', 'f_dc_0', 'f_dc_1', 'f_dc_2', 'opacity',
    'scale_0', 'scale_1', 'scale_2', 'rot_0', 'rot_1', 'rot_2', 'rot_3',
)


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _source_hashes(*roots):
    return {path: _sha256(path) for root in roots for path in root.rglob('*') if path.is_file()}


def _read_vertices(path, count):
    header, delimiter, data = path.read_bytes().partition(b'end_header\n')
    assert delimiter
    lines = [line for line in header.decode('ascii').splitlines() if not line.startswith('comment ')]
    assert lines == ['ply', 'format binary_little_endian 1.0', f'element vertex {count}',
                     *(f'property float {name}' for name in PLY_FIELDS)]
    assert len(data) == count * len(PLY_FIELDS) * 4
    return np.frombuffer(data, dtype='<f4').reshape(count, len(PLY_FIELDS))


def _rotated_snapshot(tmp_path):
    directory, keyframes = make_snapshot(tmp_path)
    rigid_update(directory, keyframes)
    map_path = directory / 'map.json'
    document = json.loads(map_path.read_text())
    for row in document['entries']:
        anchor = int(row['anchor_keyframe_id'])
        row['binding']['parent_from_submap'] = pose(5, 10 + anchor, 3, True).ravel().tolist()
    pose_path = keyframes / 'online_submaps/poses/1.yml'
    history = yaml.safe_load(pose_path.read_text())
    for entry in history['poses']:
        entry['map_from_body'] = transform(pose(5, 10 + int(entry['id']), 3, True))
    pose_path.write_text(yaml.safe_dump(history))

    asset = directory / 'states/1'
    state = read_state(asset)
    state.parameters['quats'][0] = [math.sqrt(0.5), math.sqrt(0.5), 0., 0.]
    state.parameters['log_scales'][0] = np.log([.01, .02, .04])
    state.parameters['color_logits'][0] = np.log([1 / 3, 1., 3.])
    state.parameters['opacity_logits'][0] = -1.5
    asset.rename(tmp_path / 'original_asset')
    write_state(asset, state)
    document['entries'][0]['asset'].update(
        manifest_sha256=_sha256(asset / 'manifest.json'),
        manifest_bytes=str((asset / 'manifest.json').stat().st_size),
    )
    map_path.write_text(json.dumps(document))
    return directory, keyframes


class ExportGaussianMapTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)

    def test_exports_graphdeco_vertices_in_final_parent_frame(self):
        directory, keyframes = _rotated_snapshot(self.root)
        original = _source_hashes(directory, keyframes)
        output = self.root / 'export'
        report = run(SimpleNamespace(map_directory=directory, keyframes=keyframes, output=output))
        self.assertEqual({path.name for path in output.iterdir()}, {'point_cloud.ply', 'report.json'})
        self.assertEqual(json.loads((output / 'report.json').read_text()), report)
        self.assertEqual(report['kind'], 'livo_atlas.gaussian_ply_export')
        self.assertEqual(report['parent_frame'], 'map')
        self.assertEqual(report['pose_version'], '1')
        self.assertEqual(report['vertex_count'], 6)
        ply = output / 'point_cloud.ply'
        self.assertEqual(report['ply_bytes'], ply.stat().st_size)
        self.assertEqual(report['ply_sha256'], _sha256(ply))
        self.assertEqual([(block['submap_id'], block['first_vertex'], block['vertex_count'], block['asset_id'])
                          for block in report['blocks']], [('0', 0, 2, '1'), ('1', 2, 2, '2'), ('2', 4, 2, '3')])
        for block in report['blocks']:
            manifest = directory / 'states' / block['asset_id'] / 'manifest.json'
            self.assertEqual(block['manifest_sha256'], _sha256(manifest))
        self.assertEqual(_source_hashes(directory, keyframes), original)

        vertices = _read_vertices(ply, 6)
        np.testing.assert_array_equal(vertices[:, :3], [
            [5, 10, 7], [5, 11, 7], [5, 12, 7], [5, 13, 7], [5, 14, 7], [5, 15, 7],
        ])
        np.testing.assert_array_equal(vertices[:, 3:6], np.zeros((6, 3)))
        np.testing.assert_allclose(vertices[0, 6:9], np.array([-.25, 0., .25]) / 0.28209479177387814)
        self.assertEqual(vertices[0, 9], -1.5)
        np.testing.assert_allclose(vertices[0, 10:13], np.log([.01, .02, .04]))
        # Rz(90) composed with Rx(90) yields this quaternion up to its global sign.
        np.testing.assert_allclose(vertices[0, 13:] * np.sign(vertices[0, 13]), [.5, .5, .5, .5])
        np.testing.assert_allclose(vertices[1, 13:] * np.sign(vertices[1, 13]),
                                   [math.sqrt(.5), 0., 0., math.sqrt(.5)])

        # Run the CLI in a fresh interpreter without image or rendering dependencies.
        code = '''import importlib.abc, sys
class BlockOptionalDependencies(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in ('PIL', 'torch', 'gsplat'):
            raise AssertionError('Export imported an image or rendering dependency: ' + fullname)
sys.meta_path.insert(0, BlockOptionalDependencies())
sys.path.insert(0, sys.argv.pop(1))
from export_gaussian_map import main
sys.exit(main(sys.argv[1:]))
'''
        tool_dir = Path(__file__).resolve().parents[2] / 'tools/3dgs_probe'
        repeated = self.root / 'export_again'
        result = subprocess.run([
            sys.executable, '-c', code, str(tool_dir), '--map-directory', str(directory),
            '--keyframes', str(keyframes), '--output', str(repeated),
        ], text=True, capture_output=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((repeated / 'point_cloud.ply').read_bytes(), ply.read_bytes())
        self.assertEqual((repeated / 'report.json').read_bytes(), (output / 'report.json').read_bytes())

    def test_export_rejects_incomplete_finalization(self):
        directory, keyframes = make_snapshot(self.root)
        finalization = directory / 'finalization.json'
        document = json.loads(finalization.read_text())
        document['worker_stopped'] = 0
        finalization.write_text(json.dumps(document))

        output = self.root / 'export'
        with self.assertRaisesRegex(ValueError, '(?i)finalization'):
            run(SimpleNamespace(map_directory=directory, keyframes=keyframes, output=output))
        self.assertFalse(output.exists())

    def test_export_rejects_corrupt_finalized_assets(self):
        directory, keyframes = make_snapshot(self.root)
        archive = directory / 'states/2/gaussians.npz'
        data = bytearray(archive.read_bytes())
        data[-1] ^= 1
        archive.write_bytes(data)

        output = self.root / 'export'
        with self.assertRaisesRegex(ValueError, '(?i)digest'):
            run(SimpleNamespace(map_directory=directory, keyframes=keyframes, output=output))
        self.assertFalse(output.exists())

    def test_export_rejects_existing_output_and_paths_inside_sources(self):
        directory, keyframes = make_snapshot(self.root)
        existing = self.root / 'export'
        existing.mkdir()
        (existing / 'sentinel').write_text('keep')
        original = _source_hashes(directory, keyframes, existing)

        for output in (existing, directory / 'export', keyframes / 'export'):
            with self.subTest(output=output), self.assertRaises((ValueError, FileExistsError)):
                run(SimpleNamespace(map_directory=directory, keyframes=keyframes, output=output))
        self.assertEqual(_source_hashes(directory, keyframes, existing), original)
        self.assertFalse((directory / 'export').exists())
        self.assertFalse((keyframes / 'export').exists())

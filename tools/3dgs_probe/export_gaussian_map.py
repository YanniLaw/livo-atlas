#!/usr/bin/env python3
"""Export a finalized LivoAtlas map as a binary little-endian 3DGS PLY."""

import argparse
from contextlib import suppress
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

from gaussian_state import _digest
from joint_renderer import (_require, load_current_parameters, load_finalized_map,
                            transform_parameters, verify_snapshot)
from render_gaussian_map import _exclusive_write, _json_bytes, _new_output, _sources_report


_PLY_NAME = 'point_cloud.ply'
_REPORT_NAME = 'report.json'
_FIELDS = ('x', 'y', 'z', 'nx', 'ny', 'nz', 'f_dc_0', 'f_dc_1', 'f_dc_2',
           'opacity', 'scale_0', 'scale_1', 'scale_2', 'rot_0', 'rot_1', 'rot_2', 'rot_3')
_SH_DC = 0.28209479177387814


def _header(count):
    lines = ['ply', 'format binary_little_endian 1.0', f'element vertex {count}']
    lines.extend(f'property float {field}' for field in _FIELDS)
    return ('\n'.join(lines) + '\nend_header\n').encode('ascii')


def _vertices(parameters, parent_from_submap):
    world = transform_parameters(parameters, np.asarray(parent_from_submap, dtype='f8').reshape(4, 4))
    vertices = np.zeros((len(world['means']), len(_FIELDS)), dtype='<f4')
    vertices[:, :3] = world['means']
    # Stable sigmoid followed by the SH0 encoding used by 3DGS readers.
    rgb = np.exp(-np.logaddexp(0., -world['color_logits'].astype('f8')))
    vertices[:, 6:9] = (rgb - .5) / _SH_DC
    vertices[:, 9] = world['opacity_logits']
    vertices[:, 10:13] = world['log_scales']
    vertices[:, 13:17] = world['quats']
    return vertices


def _write_ply(path, snapshot, entries, count):
    blocks = []
    start = 0
    with path.open('xb') as stream:
        stream.write(_header(count))
        for entry in entries:
            _, parameters = load_current_parameters(snapshot, int(entry['submap_id']))
            vertices = _vertices(parameters, entry['binding']['parent_from_submap'])
            _require(len(vertices) == entry['asset_gaussian_count'], 'Exported count differs from the sealed map')
            stream.write(vertices.tobytes())
            blocks.append(dict(submap_id=entry['submap_id'], first_vertex=start, vertex_count=len(vertices),
                               asset_id=entry['asset']['asset_id'], manifest_sha256=entry['asset']['manifest_sha256']))
            start += len(vertices)
        _require(start == count, 'Exported vertex count differs from the PLY header')
    return blocks


def _publish(staging, output):
    output.mkdir(mode=0o700)
    names = (_PLY_NAME, _REPORT_NAME)
    try:
        for name in names:
            (staging / name).rename(output / name)
    except BaseException:
        for name in names:
            if not (staging / name).exists():
                with suppress(OSError):
                    (output / name).unlink()
        with suppress(OSError):
            output.rmdir()
        raise


def run(args) -> dict:
    output = _new_output(args.map_directory, args.keyframes, args.output)
    snapshot = load_finalized_map(args.map_directory, args.keyframes)
    document = snapshot.document
    entries = [entry for entry in document['entries'] if entry['availability'] == 'current']
    count = sum(entry['asset_gaussian_count'] for entry in entries)
    with TemporaryDirectory(prefix='.gaussian-ply-', dir=output.parent) as directory:
        staging = Path(directory)
        ply = staging / _PLY_NAME
        blocks = _write_ply(ply, snapshot, entries, count)
        with ply.open('rb') as stream:
            digest = _digest(stream)
        metadata = {name: document[name] for name in ('session_id', 'map_sequence', 'pose_version', 'parent_frame')}
        report = dict(schema=1, kind='livo_atlas.gaussian_ply_export', status='succeeded', **metadata,
                      representation='3dgs_sh0', ply_file=_PLY_NAME, ply_bytes=ply.stat().st_size,
                      ply_sha256=digest, vertex_count=count, blocks=blocks,
                      missing_submap_ids=[row['submap_id'] for row in document['entries']
                                          if row['availability'] != 'current'], sources=_sources_report(snapshot))
        _exclusive_write(staging / _REPORT_NAME, _json_bytes(report, 128 * 1024))
        verify_snapshot(snapshot)
        _publish(staging, output)
    return report


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-directory', type=Path, required=True)
    parser.add_argument('--keyframes', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        run(args)
    except Exception as error:
        print(f'{type(error).__name__}: {error}', file=sys.stderr)
        return 1
    print(f'Gaussian PLY: {args.output / _PLY_NAME}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Render an independent pinhole camera against a sealed Gaussian map."""

import argparse
from contextlib import suppress
from dataclasses import dataclass
import json
import os
from pathlib import Path
import resource
import sys
from tempfile import TemporaryDirectory
import time

import numpy as np

from gaussian_state import _digest, _number, _open_file, _pose, _reject_constant, _unique_object, _unsigned
from heldout_selection import run_native_selector
from joint_renderer import (FinalizedMap, _ALPHA_THRESHOLD, _require, load_current_parameters,
                            load_finalized_map, render_blocks, verify_snapshot)
from render_gaussian_map import _exclusive_write, _json_bytes, _new_output, _png, _sources_report
from spatial_metadata import extract_extents


_MAX_BLOCKS = 2
_MAX_PIXELS = 1_000_000
_CAMERA_FIELDS = {'schema', 'width', 'height', 'K', 'camera_from_parent', 'parent_frame', 'pose_version'}
_RANK_FIELDS = {'submap_id', 'candidate_pixels', 'distance', 'projection_uncertain'}


@dataclass(frozen=True)
class FreeCamera:
    width: int
    height: int
    K: np.ndarray
    camera_from_parent: np.ndarray
    parent_frame: str
    pose_version: str


@dataclass(frozen=True)
class Scene:
    snapshot: FinalizedMap
    candidates: list[dict]


def load_camera(path, snapshot) -> FreeCamera:
    with _open_file(Path(path), 16 * 1024) as stream:
        data = json.loads(stream.read(), object_pairs_hook=_unique_object,
                          parse_constant=_reject_constant)
    _require(isinstance(data, dict) and data.keys() == _CAMERA_FIELDS and
             type(data['schema']) is int and data['schema'] == 1, 'Invalid free camera fields or schema')
    width, height = data['width'], data['height']
    _require(type(width) is int and type(height) is int and width > 0 and height > 0 and
             width * height <= _MAX_PIXELS, 'Free camera exceeds its pixel budget')
    _unsigned(data['pose_version'])
    _require(data['parent_frame'] in ('map', 'odom') and
             all(data[key] == snapshot.document[key] for key in ('parent_frame', 'pose_version')),
             'Free camera frame or pose version differs from the final map')
    values, pose = data['K'], data['camera_from_parent']
    _require(isinstance(values, list) and len(values) == 9 and
             isinstance(pose, list) and len(pose) == 16, 'Invalid free camera matrix shape')
    K = np.array([_number(value) for value in values], dtype='f8').reshape(3, 3)
    _require(K[0, 0] > 0 and K[1, 1] > 0 and K[0, 1] == K[1, 0] == 0 and
             np.array_equal(K[2], [0, 0, 1]), 'Expected original pinhole intrinsics')
    with np.errstate(over='ignore', under='ignore'):
        K_float = K.astype('f4')
    _require(np.isfinite(K_float).all() and K_float[0, 0] > 0 and K_float[1, 1] > 0,
             'Free camera intrinsics exceed float32')
    return FreeCamera(width, height, K, _pose(pose), data['parent_frame'], data['pose_version'])


def load_scene(map_directory, keyframes) -> Scene:
    extents = {}

    def index_state(state):
        extents[state.metadata['submap_id']] = extract_extents(state)

    snapshot = load_finalized_map(map_directory, keyframes, state_validator=index_state)
    candidates = [
        dict(submap_id=row['submap_id'], parent_from_submap=row['binding']['parent_from_submap'],
             extents=extents[row['submap_id']])
        for row in snapshot.document['entries'] if row['availability'] == 'current'
    ]
    return Scene(snapshot, candidates)


def rank_candidates(scene, camera, selector):
    executable = Path(selector).resolve(strict=True)
    _require(executable.is_file() and os.access(executable, os.X_OK) and
             executable.stat().st_size <= 64 * 1024 * 1024, 'Invalid selector executable')
    request = dict(schema=2, camera=dict(width=camera.width, height=camera.height,
                                        K=camera.K.ravel().tolist()),
                   camera_from_parent=camera.camera_from_parent.ravel().tolist(),
                   candidates=scene.candidates)
    answer = run_native_selector(executable, request)
    _require(isinstance(answer, dict) and answer.keys() == {'schema', 'ranked'} and
             type(answer['schema']) is int and answer['schema'] == 2 and
             isinstance(answer['ranked'], list) and len(answer['ranked']) <= len(scene.candidates),
             'Invalid free-camera selector receipt')
    ranks = answer['ranked']
    eligible = {candidate['submap_id'] for candidate in scene.candidates}
    previous = None
    pixels = camera.width * camera.height
    for rank in ranks:
        _require(isinstance(rank, dict) and rank.keys() == _RANK_FIELDS and
                 isinstance(rank['submap_id'], str) and rank['submap_id'] in eligible,
                 'Selector returned an invalid or repeated submap')
        area, distance, uncertain = rank['candidate_pixels'], _number(rank['distance']), rank['projection_uncertain']
        _require(type(area) is int and 0 < area <= pixels and distance >= 0 and
                 type(uncertain) is int and uncertain in (0, 1) and (not uncertain or area == pixels),
                 'Invalid selector projection')
        key = (-area, distance, int(rank['submap_id']))
        _require(previous is None or previous < key, 'Selector returned submaps out of rank order')
        previous = key
        eligible.remove(rank['submap_id'])
    return ranks


def render_view(scene, camera, selector, device=None, *, renderer=render_blocks):
    started = time.perf_counter()
    snapshot = scene.snapshot
    document = snapshot.document
    _require(camera.parent_frame == document['parent_frame'] and camera.pose_version == document['pose_version'],
             'Free camera frame or pose version differs from the final map')
    verify_snapshot(snapshot)
    ranked = rank_candidates(scene, camera, selector)
    selected = sorted(int(item['submap_id']) for item in ranked[:_MAX_BLOCKS])
    timings = {'selection_seconds': time.perf_counter() - started}
    sources = []
    result = None
    covered = 0
    if selected:
        loaded = time.perf_counter()
        blocks = []
        for submap in selected:
            row, parameters = load_current_parameters(snapshot, submap)
            parent_from_submap = np.asarray(row['binding']['parent_from_submap'], dtype='f8').reshape(4, 4)
            blocks.append((submap, parameters, camera.camera_from_parent @ parent_from_submap))
            sources.append(dict(submap_id=row['submap_id'], asset_id=row['asset']['asset_id'],
                                manifest_sha256=row['asset']['manifest_sha256'],
                                gaussian_count=row['asset_gaussian_count']))
        timings['selected_load_seconds'] = time.perf_counter() - loaded
        if device is None:
            setup = time.perf_counter()
            import torch
            from online_model import checked_cuda_device

            device = checked_cuda_device()
            torch.set_num_threads(1)
            timings['cuda_setup_seconds'] = time.perf_counter() - setup
        result = renderer(blocks, camera.K, camera.width, camera.height, device)
        timings.update(result['timings'])
        covered = int(np.count_nonzero(result['alpha'] >= _ALPHA_THRESHOLD))
    verify_snapshot(snapshot)
    timings['total_view_seconds'] = time.perf_counter() - started
    report = dict(
        schema=1, kind='livo_atlas.gaussian_free_view', status='passed',
        **{key: document[key] for key in ('session_id', 'map_sequence', 'pose_version', 'parent_frame')},
        camera=dict(width=camera.width, height=camera.height, K=camera.K.ravel().tolist(),
                    camera_from_parent=camera.camera_from_parent.ravel().tolist()),
        coverage_status='rendered' if result is not None else 'no_candidates',
        selected_ids=list(map(str, selected)), selected_assets=sources, ranked_candidates=ranked,
        covered_pixels=covered, image_pixels=camera.width * camera.height,
        alpha_threshold=_ALPHA_THRESHOLD, timings=timings,
        gaussian_count=result['gaussian_count'] if result is not None else 0,
        gpu_peak_allocated_bytes=result['gpu_peak_allocated_bytes'] if result is not None else 0,
        gpu_peak_reserved_bytes=result['gpu_peak_reserved_bytes'] if result is not None else 0,
        rss_peak_bytes=int(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss) * 1024)
    return report, result


def run(args):
    started = time.perf_counter()
    output = _new_output(args.map_directory, args.keyframes, args.output)
    scene = load_scene(args.map_directory, args.keyframes)
    camera = load_camera(args.camera, scene.snapshot)
    validated = time.perf_counter()
    report, result = render_view(scene, camera, args.selector_executable)
    report['sources'] = _sources_report(scene.snapshot)
    report['timings']['read_validate_seconds'] = validated - started
    with TemporaryDirectory(prefix='.gaussian-view-', dir=output.parent) as directory:
        staging = Path(directory) / 'result'
        staging.mkdir(mode=0o700)
        artifacts = {}
        if result is not None:
            _png(staging / 'render.png', result['rgb'])
            with (staging / 'render.npz').open('xb') as stream:
                np.savez_compressed(stream, rgb=result['rgb'], alpha=result['alpha'], depth_m=result['depth_m'],
                                    valid_mask=(result['alpha'] >= _ALPHA_THRESHOLD).astype(np.uint8))
            for path in staging.iterdir():
                with path.open('rb') as stream:
                    artifacts[path.name] = dict(bytes=path.stat().st_size, sha256=_digest(stream))
        report['artifacts'] = artifacts
        _exclusive_write(staging / 'report.json', _json_bytes(report, 64 * 1024))
        verify_snapshot(scene.snapshot)
        output.mkdir(mode=0o700)
        try:
            staging.rename(output)
        except OSError:
            with suppress(OSError):
                output.rmdir()
            raise
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('map-directory', 'keyframes', 'camera', 'selector-executable', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        run(args)
    except Exception as error:
        print(f'{type(error).__name__}: {error}', file=sys.stderr)
        return 1
    print(f'Render report: {args.output / "report.json"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""List persisted Gaussian submaps and verify a selected asset on demand."""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path

import numpy as np

from gaussian_map import (_check_finalization_counts, _check_finalization_frontier,
                          _check_finalization_header, _check_map,
                          _check_successful_finalization, _flag, _materialize_poses,
                          _parse_json, _parse_yaml, _raw_poses, _read_map_asset,
                          _read_map_parameters, _require, _require_directory, _unchanged)
from gaussian_state import GaussianState, _open_file, _unsigned


_HEADERS = (('map.json', 512 * 1024), ('status.json', 512 * 1024),
            ('finalization.json', 16 * 1024))


@dataclass(frozen=True)
class GaussianSubmap:
    submap_id: int
    asset_id: int
    source_pose_version: int
    parent_from_submap: tuple[tuple[float, ...], ...]
    trained_frame_ids: tuple[int, ...]
    gaussian_count: int


@dataclass(frozen=True)
class GaussianCatalog:
    session_id: str
    map_sequence: int
    pose_version: int
    frame_count: int
    parent_frame: str
    status: str
    reason: str
    submaps: tuple[GaussianSubmap, ...]
    _directory: Path = field(repr=False)
    _headers: tuple[bytes, ...] = field(repr=False)
    recorded_pose_version: int | None = None
    recorded_frame_count: int | None = None
    needs_rebuild: tuple[int, ...] = ()
    _pose_inputs: tuple[tuple[Path, bytes], ...] = field(default=(), repr=False)


def _read(path, maximum=512 * 1024):
    with _open_file(path, maximum) as stream:
        return stream.read()


def _read_headers(directory):
    return tuple(_read(directory / filename, maximum) for filename, maximum in _HEADERS)


def _read_rebinding(keyframes, version, recorded_version, recorded_frames, recorded_optimized):
    pose_root = keyframes / 'online_submaps/poses'
    _require_directory(pose_root)
    inputs = []

    def track_yaml(path):
        payload = _read(path)
        inputs.append((path, hashlib.sha256(payload).digest()))
        return _parse_yaml(payload)

    data = track_yaml(pose_root / (str(version) + '.yml'))
    count = _unsigned(data['frame_count'])
    optimized = _unsigned(data['optimized_frame_count'])
    _require(isinstance(data['poses'], list) and 0 < optimized <= count == len(data['poses']) and
             optimized >= recorded_optimized, 'Target pose snapshot has an invalid or regressed frontier')
    frame_count = max(recorded_frames, count)
    raw = _raw_poses(keyframes, frame_count, historical=True, read_yaml=track_yaml, rotation_tolerance=1e-4)
    predecessors = {}
    if version > recorded_version + 1:
        for path in pose_root.iterdir():
            text = path.stem
            if path.suffix == '.yml' and len(text) <= 20 and text.isdecimal():
                previous = int(text)
                if text == str(previous) and recorded_version < previous < version:
                    predecessors[previous] = path
        _require(len(predecessors) == version - recorded_version - 1,
                 'Target pose history must contain consecutive versions')
    prior_count = 0
    if recorded_version:
        recorded = track_yaml(pose_root / (str(recorded_version) + '.yml'))
        prior_count = _unsigned(recorded['frame_count'])
        _require(prior_count <= count, 'Target pose history has a regressed frontier')
    prior_optimized = recorded_optimized
    for previous, path in sorted(predecessors.items()):
        snapshot = track_yaml(path)
        previous_count = _unsigned(snapshot['frame_count'])
        previous_optimized = _unsigned(snapshot['optimized_frame_count'])
        _require(prior_count <= previous_count <= count and
                 prior_optimized <= previous_optimized <= optimized,
                 'Target pose history has a regressed frontier')
        _materialize_poses(raw[:previous_count], snapshot, previous, previous_optimized,
                           validate_frozen=True)
        prior_count, prior_optimized = previous_count, previous_optimized
    poses = _materialize_poses(raw, data, version, optimized, validate_frozen=True)
    return poses, tuple(inputs)


def _check_pose_inputs(inputs):
    _require(all(hashlib.sha256(_read(path)).digest() == expected for path, expected in inputs),
             'Target pose archive changed since rebinding')


def _check_failed_frontier(data, status, finalization):
    _require(status.get('status') == 'failed' and _flag(status['ready']) == 0 and
             status['preview'] == '' and _flag(finalization['target_valid']) == 0,
             'Failed Gaussian map lacks matching terminal status')
    _require(_unsigned(status['last_confirmed_map_sequence']) > 0 and
             status['last_confirmed_map_sequence'] == data['map_sequence'] and
             status['last_confirmed_pose_version'] == data['pose_version'],
             'Visible map differs from the last confirmed map sequence or pose version')
    reason = finalization['reason']
    _require(isinstance(reason, str) and reason and reason == status['reason'],
             'Gaussian failure reason differs from terminal status')


def _submap(row, binding=None):
    if binding is None:
        binding = row['binding']['parent_from_submap']
    return GaussianSubmap(
        submap_id=_unsigned(row['submap_id']),
        asset_id=_unsigned(row['asset']['asset_id']),
        source_pose_version=_unsigned(row['asset_source']['pose_version']),
        parent_from_submap=tuple(tuple(binding[i:i + 4]) for i in range(0, 16, 4)),
        trained_frame_ids=tuple(map(_unsigned, row['asset_trained_frame_ids'])),
        gaussian_count=row['asset_gaussian_count'],
    )


def open_catalog(map_directory: Path, keyframes: Path, *,
                 target_pose_version: int | None = None) -> GaussianCatalog:
    """Validate a stopped session's recorded map without opening its NPZ files."""
    directory = Path(map_directory).resolve(strict=True)
    keyframes = Path(keyframes).resolve(strict=True)
    headers = _read_headers(directory)
    data, status, finalization = map(_parse_json, headers)
    _require(all(isinstance(value, dict) for value in (data, status, finalization)),
             'Gaussian catalog headers must be JSON objects')
    _check_finalization_header(finalization)
    outcome = finalization['status']
    _require(outcome in ('failed', 'succeeded'), 'Gaussian session has no usable finalization')
    if outcome == 'failed':
        _check_failed_frontier(data, status, finalization)
    else:
        _require(status.get('status') != 'failed', 'Successful finalization has failed status')
    _check_finalization_frontier(finalization, data)
    report, _, _, _ = _check_map(directory, keyframes, data, status, historical=True)

    rows = [row for row in data['entries'] if 'asset' in row]
    if outcome == 'succeeded':
        _check_successful_finalization(finalization, data, report)
    else:
        _check_finalization_counts(finalization, report)
        values = finalization['asset_ids']
        _require(isinstance(values, list) and len(values) <= 32 and
                 [_unsigned(value) for value in values] ==
                 sorted(_unsigned(row['asset']['asset_id']) for row in rows),
                 'Finalization asset IDs differ from the confirmed catalog')
    version, frames, parent = report['pose_version'], report['frame_count'], data['parent_frame']
    rebound = {}
    if target_pose_version is None:
        submaps = tuple(_submap(row) for row in rows if row['asset_current'])
    else:
        _require(type(target_pose_version) is int and version < target_pose_version <= 2**64 - 1,
                 'Target pose version must be newer than the recorded version')
        poses, inputs = _read_rebinding(keyframes, target_pose_version, version, frames,
                                       _unsigned(data['optimized_frame_count']))
        current, needs_rebuild = [], []
        for row in rows:
            if _unchanged(row['asset_source'], poses, archived=True):
                anchor = _unsigned(row['anchor_keyframe_id'])
                current.append(_submap(row, poses[anchor].ravel().tolist()))
            else:
                needs_rebuild.append(_unsigned(row['submap_id']))
        submaps = tuple(current)
        rebound = dict(recorded_pose_version=version, recorded_frame_count=frames,
                       needs_rebuild=tuple(needs_rebuild), _pose_inputs=inputs)
        version, frames, parent = target_pose_version, len(poses), 'map'
        _check_pose_inputs(inputs)
    _require(_read_headers(directory) == headers, 'Gaussian catalog changed during inspection')
    return GaussianCatalog(data['session_id'], report['map_sequence'], version, frames, parent,
                           outcome, finalization['reason'], submaps, directory, headers, **rebound)


def _load_submap(catalog, submap_id, read_asset):
    _require(type(submap_id) is int and submap_id >= 0, 'Invalid submap ID')
    _require(submap_id not in catalog.needs_rebuild, 'Submap needs_rebuild at the target pose version')
    entry = next((entry for entry in catalog.submaps if entry.submap_id == submap_id), None)
    _require(entry is not None, 'Submap has no usable persisted asset in this catalog')
    directory = catalog._directory
    _require(_read_headers(directory) == catalog._headers, 'Gaussian catalog changed since opening')
    _check_pose_inputs(catalog._pose_inputs)
    row = _parse_json(catalog._headers[0])['entries'][entry.submap_id]
    states = directory / 'states'
    _require_directory(states)
    asset = read_asset(states / str(entry.asset_id), row, catalog.session_id, entry.trained_frame_ids)
    _check_pose_inputs(catalog._pose_inputs)
    _require(_read_headers(directory) == catalog._headers, 'Gaussian catalog changed during load')
    return entry, asset


def load_submap(catalog: GaussianCatalog, submap_id: int) -> tuple[GaussianSubmap, GaussianState]:
    """Read and validate the complete state for training or archival inspection."""
    return _load_submap(catalog, submap_id, _read_map_asset)


def load_submap_parameters(
    catalog: GaussianCatalog, submap_id: int,
) -> tuple[GaussianSubmap, dict[str, np.ndarray]]:
    """Read the selected render parameters and return their checked map binding."""
    return _load_submap(catalog, submap_id, _read_map_parameters)


def _describe_submap(entry):
    return dict(submap_id=str(entry.submap_id), asset_id=str(entry.asset_id),
                source_pose_version=str(entry.source_pose_version),
                parent_from_submap=entry.parent_from_submap,
                trained_frame_ids=list(map(str, entry.trained_frame_ids)),
                gaussian_count=entry.gaussian_count)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-directory', type=Path, required=True)
    parser.add_argument('--keyframes', type=Path, required=True)
    parser.add_argument('--submap-id', type=_unsigned, help='Validate and load one listed submap')
    parser.add_argument('--target-pose-version', type=_unsigned, help='Rebind to a later archived pose version')
    args = parser.parse_args(argv)
    try:
        catalog = open_catalog(args.map_directory, args.keyframes,
                               target_pose_version=args.target_pose_version)
        report = dict(session_id=catalog.session_id, map_sequence=str(catalog.map_sequence),
                      pose_version=str(catalog.pose_version), frame_count=str(catalog.frame_count),
                      parent_frame=catalog.parent_frame, status=catalog.status,
                      reason=catalog.reason, submaps=[_describe_submap(entry) for entry in catalog.submaps])
        if catalog.recorded_pose_version is not None:
            report.update(recorded_pose_version=str(catalog.recorded_pose_version),
                          recorded_frame_count=str(catalog.recorded_frame_count),
                          needs_rebuild=list(map(str, catalog.needs_rebuild)))
        if args.submap_id is not None:
            entry, _ = load_submap(catalog, args.submap_id)
            report['loaded_submap'] = _describe_submap(entry)
        print(json.dumps(report, indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError) as error:
        parser.exit(1, f'gaussian_catalog: {error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

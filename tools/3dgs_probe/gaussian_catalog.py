"""List persisted Gaussian submaps and verify a selected asset on demand."""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
from pathlib import Path

from gaussian_map import (_check_finalization_counts, _check_finalization_frontier,
                          _check_finalization_header, _check_map,
                          _check_successful_finalization, _flag, _parse_json,
                          _read_map_asset, _require, _require_directory)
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


def _read_headers(directory):
    result = []
    for filename, maximum in _HEADERS:
        with _open_file(directory / filename, maximum) as stream:
            result.append(stream.read())
    return tuple(result)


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


def _submap(row):
    binding = row['binding']['parent_from_submap']
    return GaussianSubmap(
        submap_id=_unsigned(row['submap_id']),
        asset_id=_unsigned(row['asset']['asset_id']),
        source_pose_version=_unsigned(row['asset_source']['pose_version']),
        parent_from_submap=tuple(tuple(binding[i:i + 4]) for i in range(0, 16, 4)),
        trained_frame_ids=tuple(map(_unsigned, row['asset_trained_frame_ids'])),
        gaussian_count=row['asset_gaussian_count'],
    )


def open_catalog(map_directory: Path, keyframes: Path) -> GaussianCatalog:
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
    submaps = tuple(_submap(row) for row in rows if row['asset_current'])
    _require(_read_headers(directory) == headers, 'Gaussian catalog changed during inspection')
    return GaussianCatalog(data['session_id'], report['map_sequence'], report['pose_version'],
                           report['frame_count'], data['parent_frame'], outcome,
                           finalization['reason'], submaps, directory, headers)


def load_submap(catalog: GaussianCatalog, submap_id: int) -> tuple[GaussianSubmap, GaussianState]:
    """Read and validate the selected submap's owned arrays and source identity."""
    _require(type(submap_id) is int and submap_id >= 0, 'Invalid submap ID')
    entry = next((entry for entry in catalog.submaps if entry.submap_id == submap_id), None)
    _require(entry is not None, 'Submap has no usable persisted asset in this catalog')
    directory = catalog._directory
    _require(_read_headers(directory) == catalog._headers, 'Gaussian catalog changed since opening')
    row = _parse_json(catalog._headers[0])['entries'][entry.submap_id]
    states = directory / 'states'
    _require_directory(states)
    state = _read_map_asset(states / str(entry.asset_id), row, catalog.session_id,
                            entry.trained_frame_ids)
    _require(_read_headers(directory) == catalog._headers, 'Gaussian catalog changed during load')
    return entry, state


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
    args = parser.parse_args(argv)
    try:
        catalog = open_catalog(args.map_directory, args.keyframes)
        report = dict(session_id=catalog.session_id, map_sequence=str(catalog.map_sequence),
                      pose_version=str(catalog.pose_version), frame_count=str(catalog.frame_count),
                      parent_frame=catalog.parent_frame, status=catalog.status,
                      reason=catalog.reason, submaps=[_describe_submap(entry) for entry in catalog.submaps])
        if args.submap_id is not None:
            entry, _ = load_submap(catalog, args.submap_id)
            report['loaded_submap'] = _describe_submap(entry)
        print(json.dumps(report, indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError) as error:
        parser.exit(1, f'gaussian_catalog: {error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

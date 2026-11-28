"""Bounds and field validation for schema 2 free-camera previews."""

import numpy as np

from online_protocol import _SESSION, _dimensions, _integer, _number, _pose, _unsigned


CAPABILITY = 'free_camera_v1'
MESSAGE_TYPES = ('free_camera', 'free_camera_ok', 'free_camera_error')
MAX_ERROR_BYTES = 1024
IDENTITY_FIELDS = ('session_id', 'job_id', 'request_id', 'map_sequence', 'pose_version',
                   'parent_frame', 'width', 'height')
_ROOT = {'schema', 'type', *IDENTITY_FIELDS}
_SOURCE = {'submap_id', 'source_generation', 'content_job_id', 'asset_id',
           'gaussian_count', 'parent_from_submap'}


def _keys(data, expected):
    if not isinstance(data, dict) or data.keys() != expected:
        raise ValueError('Invalid free-camera fields')


def _positive(header, key):
    if not _unsigned(header.get(key), key):
        raise ValueError('Expected positive ' + key)


def validate_free_camera_message(header, body):
    kind = header['type']
    if (type(header.get('schema')) is not int or header['schema'] != 2 or
            not isinstance(header.get('session_id'), str) or
            not _SESSION.fullmatch(header['session_id']) or not isinstance(body, bytes)):
        raise ValueError('Invalid free-camera message')
    for key in ('job_id', 'request_id', 'map_sequence'):
        _positive(header, key)
    version = _unsigned(header.get('pose_version'), 'pose version')
    if header.get('parent_frame') != ('map' if version else 'odom'):
        raise ValueError('Free-camera frame differs from the pose version')
    _, _, pixels = _dimensions(header)
    if kind == 'free_camera':
        _keys(header, _ROOT | {'K', 'camera_from_parent', 'sources'})
        if body:
            raise ValueError('Unexpected free-camera request body')
        values = header['K']
        if not isinstance(values, list) or len(values) != 9:
            raise ValueError('Invalid free-camera intrinsics')
        values = [_number(value, 'camera intrinsic') for value in values]
        with np.errstate(over='ignore', under='ignore'):
            float_intrinsic = np.asarray(values, dtype=np.float32)
        if (not np.isfinite(float_intrinsic).all() or
                float_intrinsic[0] <= 0 or float_intrinsic[4] <= 0 or values[8] != 1 or
                any(values[index] != 0 for index in (1, 3, 6, 7))):
            raise ValueError('Invalid free-camera pinhole geometry')
        _pose(header['camera_from_parent'], 'camera pose')
        sources = header['sources']
        if not isinstance(sources, list) or len(sources) > 32:
            raise ValueError('Too many free-camera sources')
        ids, assets = [], []
        for source in sources:
            _keys(source, _SOURCE)
            ids.append(_unsigned(source['submap_id'], 'submap ID'))
            assets.append(_unsigned(source['asset_id'], 'asset ID'))
            for key in ('source_generation', 'content_job_id'):
                _positive(source, key)
            _integer(source['gaussian_count'], 'Gaussian count', 1, 10_000)
            _pose(source['parent_from_submap'], 'submap pose')
        if (ids != sorted(set(ids)) or any(submap >= 512 for submap in ids) or
                len(assets) != len(set(assets))):
            raise ValueError('Free-camera sources must be disjoint and ordered')
        return
    if kind == 'free_camera_error':
        _keys(header, _ROOT | {'message'})
        detail = header['message']
        if (not isinstance(detail, str) or not detail or
                len(detail.encode('utf-8')) > MAX_ERROR_BYTES or body):
            raise ValueError('Invalid free-camera error')
        return
    if kind != 'free_camera_ok':
        raise ValueError('Unsupported free-camera message')
    _keys(header, _ROOT | {'selected_ids', 'gaussian_count', 'covered_pixels',
                           'selection_seconds', 'render_seconds', 'gpu_peak_allocated_bytes'})
    selected = header['selected_ids']
    if not isinstance(selected, list) or len(selected) > 2:
        raise ValueError('Too many selected free-camera sources')
    selected = [_unsigned(value, 'selected submap ID') for value in selected]
    if selected != sorted(set(selected)) or any(submap >= 512 for submap in selected):
        raise ValueError('Selected submaps must be ordered and unique')
    _integer(header['gaussian_count'], 'Gaussian count', len(selected), 10_000 * len(selected))
    _integer(header['covered_pixels'], 'covered pixel count', 0, pixels if selected else 0)
    _unsigned(header['gpu_peak_allocated_bytes'], 'peak GPU memory')
    for key in ('selection_seconds', 'render_seconds'):
        if _number(header[key], key) < 0:
            raise ValueError('Free-camera durations must be nonnegative')
    if len(body) != (pixels * 3 if selected else 0):
        raise ValueError('Invalid free-camera image size')

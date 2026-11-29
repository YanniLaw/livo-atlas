"""Render an independent camera from confirmed online Gaussian content."""

from time import perf_counter
from types import SimpleNamespace

import numpy as np

from free_camera_protocol import IDENTITY_FIELDS, MAX_ERROR_BYTES
from gaussian_coverage_selection import build_sketches, choose_complementary_pair, project_coverage
from joint_renderer import _ALPHA_THRESHOLD, infer_blocks


_CONTENT = ('submap_id', 'source_generation', 'content_job_id')


def local_sketch(submap_id, parameters):
    return build_sketches({submap_id: (parameters, np.eye(4))})[submap_id]


def _confirmed_sketch(actor, source):
    content = {key: source[key] for key in _CONTENT}
    count = source['gaussian_count']
    asset_id = int(source['asset_id'])
    if (actor.content is not None and actor.content['submap_id'] == content['submap_id'] and
            actor.content != content):
        raise ValueError('Free-camera content is superseded by the resident confirmation')
    if asset_id:
        known = actor.assets.get(asset_id)
        if (asset_id not in actor.references or known is None or
                any(known[key] != value for key, value in content.items()) or
                known['gaussian_count'] != count):
            raise ValueError('Free-camera asset differs from acknowledged content')
        return known['free_camera_sketch']
    if (actor.confirmed_state is None or actor.content != content or
            actor.confirmed_state.origin_ids.size != count):
        raise ValueError('Free-camera source differs from confirmed resident content')
    return actor.confirmed_sketch


def _parameters(actor, source):
    asset_id = int(source['asset_id'])
    if not asset_id:
        return actor.confirmed_state.parameters
    cache = actor.free_camera_parameters
    parameters = cache.pop(asset_id, None)
    if parameters is None:
        expected = {key: source[key] for key in _CONTENT}
        expected.update(asset_id=source['asset_id'],
                        manifest_sha256=actor.assets[asset_id]['manifest_sha256'])
        state, _, _ = actor._source(expected, parameters_only=True)
        parameters = state.parameters
    cache[asset_id] = parameters
    if len(cache) > 2:
        cache.popitem(last=False)
    return parameters


def _error(header, error):
    detail = str(error)
    while len(ascii(detail)) > MAX_ERROR_BYTES:
        detail = detail[:len(detail) // 2]
    return dict(header, type='free_camera_error', message=ascii(detail)), b''


def free_camera_operation(actor, header):
    if (int(header['map_sequence']) != actor.map_sequence or
            header['pose_version'] != actor.map_pose_version or
            int(header['pose_version']) < actor._max_version or actor.pending_checkpoint is not None):
        raise ValueError('Free-camera request differs from the acknowledged map')
    started = perf_counter()
    width, height = header['width'], header['height']
    intrinsic = np.asarray(header['K'], dtype='f8').reshape(3, 3)
    camera_from_parent = np.asarray(header['camera_from_parent'], dtype='f8').reshape(4, 4)
    identity = dict(schema=2, **{key: header[key] for key in IDENTITY_FIELDS})
    sources = [(source, _confirmed_sketch(actor, source)) for source in header['sources']]
    masks, candidates = {}, {}
    try:
        for source, sketch in sources:
            key = int(source['submap_id'])
            binding = np.asarray(source['parent_from_submap'], dtype='f8').reshape(4, 4)
            with np.errstate(over='ignore', invalid='ignore'):
                transform = camera_from_parent @ binding
            camera = SimpleNamespace(K=intrinsic, width=width, height=height, camera_from_parent=transform)
            masks[key] = project_coverage(sketch, camera)
            candidates[key] = (source, transform)
        selected = choose_complementary_pair(masks, ())
    except (ValueError, RuntimeError, MemoryError) as error:
        return _error(identity, error)
    prepared = perf_counter()
    result = dict(identity, type='free_camera_ok',
                  selected_ids=[str(key) for key in selected], gaussian_count=0,
                  covered_pixels=0, selection_seconds=prepared - started,
                  render_seconds=0, gpu_peak_allocated_bytes='0')
    if not selected:
        return result, b''

    blocks = []
    for key in selected:
        source, transform = candidates[key]
        blocks.append((key, _parameters(actor, source), transform))
    try:
        view = infer_blocks(blocks, intrinsic, width, height, actor.device)
        rgb = np.rint(np.clip(view['rgb'], 0, 1) * 255).astype(np.uint8).tobytes()
        result.update(gaussian_count=view['gaussian_count'],
                      covered_pixels=int(np.count_nonzero(view['alpha'] >= _ALPHA_THRESHOLD)),
                      render_seconds=perf_counter() - prepared,
                      gpu_peak_allocated_bytes=str(view['gpu_peak_allocated_bytes']))
    except (ValueError, RuntimeError, MemoryError) as error:
        return _error(identity, error)
    return result, rgb

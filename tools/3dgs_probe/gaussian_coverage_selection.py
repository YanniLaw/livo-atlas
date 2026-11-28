"""Estimate complementary submap coverage from a bounded CPU sketch."""

from dataclasses import dataclass

import numpy as np

from gaussian_state import _pose


_MAX_GAUSSIANS = 10_000
_MAX_SAMPLES = 1024
_MAX_GRID_SIZE = 64
_MAX_IMAGE_PIXELS = 1_000_000
_MAX_BLOCKS = 32
_NEAR = .01
_FAR = 1.e10
_MIN_EXTINCTION = -np.log1p(-.05)


@dataclass(frozen=True)
class BlockSketch:
    means: np.ndarray
    scales: np.ndarray
    extinction: np.ndarray


def build_sketches(blocks) -> dict[int, BlockSketch]:
    """Sample evenly spaced indices and express their centers in the parent frame."""
    if len(blocks) > _MAX_BLOCKS:
        raise ValueError('Coverage sketch exceeds the submap budget')
    sketches = {}
    for submap_id, (parameters, parent_from_submap) in blocks.items():
        means = np.asarray(parameters['means'], dtype=np.float64)
        log_scales = np.asarray(parameters['log_scales'], dtype=np.float64)
        logits = np.asarray(parameters['opacity_logits'], dtype=np.float64)
        count = len(logits) if logits.ndim == 1 else 0
        if (type(submap_id) is not int or submap_id < 0 or not 1 <= count <= _MAX_GAUSSIANS or
                means.shape != (count, 3) or log_scales.shape != (count, 3) or
                not all(np.isfinite(values).all() for values in (means, log_scales, logits))):
            raise ValueError('Invalid submap parameters for coverage')
        samples = min(count, _MAX_SAMPLES)
        indices = ((2 * np.arange(samples) + 1) * count) // (2 * samples)
        pose = _pose(parent_from_submap)
        with np.errstate(over='ignore', invalid='ignore', under='ignore'):
            parent_means = means[indices] @ pose[:3, :3].T + pose[:3, 3]
            # The geometric mean of the two longest axes approximates area
            # with one scale per sample and omits orientation.
            scales = np.exp(np.sort(log_scales[indices], axis=1)[:, 1:].mean(axis=1))
            opacity = np.exp(-np.logaddexp(0., -logits[indices]))
            extinction = -np.log1p(-np.minimum(opacity, .99)) * (count / samples)
        if (not np.isfinite(parent_means).all() or not np.isfinite(scales).all() or
                not np.all(scales > 0)):
            raise ValueError('Invalid centers or scales in coverage sketch')
        sketches[submap_id] = BlockSketch(parent_means, scales, extinction)
    return sketches


def project_coverage(sketch, camera) -> np.ndarray:
    """Accumulate splat opacity estimates on a pixel-edge-aligned coarse grid."""
    width, height = camera.width, camera.height
    if (type(width) is not int or type(height) is not int or width <= 0 or height <= 0 or
            width * height > _MAX_IMAGE_PIXELS):
        raise ValueError('Coverage camera exceeds the image budget')
    image_size = np.array([width, height])
    shrink = min(1., _MAX_GRID_SIZE / max(width, height))
    cols, rows = np.maximum(1, np.rint(image_size * shrink)).astype(int)
    grid_size = np.array([cols, rows])
    pixel_scale = grid_size / image_size
    K = np.asarray(camera.K, dtype=np.float64)
    if (K.shape != (3, 3) or not np.isfinite(K).all() or
            K[0, 0] <= 0. or K[1, 1] <= 0. or K[0, 1] != 0. or K[1, 0] != 0. or
            not np.array_equal(K[2], [0., 0., 1.])):
        raise ValueError('Invalid intrinsics for coverage projection')
    pose = _pose(camera.camera_from_parent)
    with np.errstate(over='ignore', invalid='ignore'):
        positions = sketch.means @ pose[:3, :3].T + pose[:3, 3]
    if not np.isfinite(positions).all():
        raise ValueError('Coverage projection exceeds its coordinate range')
    in_depth = (positions[:, 2] >= _NEAR) & (positions[:, 2] <= _FAR)
    z = positions[in_depth, 2, None]
    ratios = positions[in_depth, :2] / z
    focal = K.diagonal()[:2]
    center = K[:2, 2] + .5
    with np.errstate(over='ignore', divide='ignore', invalid='ignore'):
        coords = (ratios * focal + center) * pixel_scale
        # Limit the lateral Jacobian outside the field of view, as in
        # gsplat's pinhole projection, while keeping the projected centers.
        limited = np.clip(ratios, -(center + .15 * image_size) / focal,
                          (1.15 * image_size - center) / focal)
        sigma = np.hypot((sketch.scales[in_depth, None] / z) * focal * np.hypot(1., limited),
                         np.sqrt(.3)) * pixel_scale
        low = np.floor(coords - 2 * sigma)
        high = np.ceil(coords + 2 * sigma)
    if not np.isfinite(low).all() or not np.isfinite(high).all():
        raise ValueError('Nonfinite projected coverage footprint')
    intersects = np.all((high > 0.) & (low < grid_size), axis=1)
    low, high = low[intersects], high[intersects]
    sigma = sigma[intersects]
    # Spread each Gaussian's integrated opacity across its quantized
    # rectangle. Clipping affects the update area but not the normalization.
    fraction = (sigma / np.maximum(high - low, 1.)).prod(axis=1)
    weight = sketch.extinction[in_depth][intersects] * (2 * np.pi) * fraction
    x0, y0 = np.maximum(low, 0.).astype(int).T
    x1, y1 = np.minimum(high, grid_size).astype(int).T
    difference = np.zeros((rows + 1, cols + 1))
    np.add.at(difference, (y0, x0), weight)
    np.add.at(difference, (y1, x0), -weight)
    np.add.at(difference, (y0, x1), -weight)
    np.add.at(difference, (y1, x1), weight)
    extinction = difference.cumsum(axis=0).cumsum(axis=1)
    return extinction[:-1, :-1] >= _MIN_EXTINCTION


def choose_complementary_pair(masks, baseline_order) -> tuple[int, ...]:
    """Choose the largest mask and then its largest uncovered complement."""
    if not masks:
        return ()
    rank = {submap_id: index for index, submap_id in enumerate(baseline_order)}
    ids = sorted(masks, key=lambda submap_id: (rank.get(submap_id, len(rank)), submap_id))
    area = {submap_id: np.count_nonzero(masks[submap_id]) for submap_id in ids}
    first = max(ids, key=area.__getitem__)
    if area[first] == 0:
        return ()
    remaining = [submap_id for submap_id in ids if submap_id != first]
    if not remaining:
        return (first,)
    uncovered = ~masks[first]
    added = {submap_id: np.count_nonzero(masks[submap_id] & uncovered) for submap_id in remaining}
    second = max(remaining, key=added.__getitem__)
    return tuple(sorted((first, second))) if added[second] else (first,)


def select_coverage_pair(sketches, camera, baseline_order) -> tuple[int, ...]:
    masks = {submap_id: project_coverage(sketch, camera) for submap_id, sketch in sketches.items()}
    return choose_complementary_pair(masks, baseline_order)

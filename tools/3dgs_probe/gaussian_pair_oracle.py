"""Measure the exact two-block coverage bound on a sealed Gaussian map."""

from itertools import combinations

import numpy as np

from joint_renderer import (
    _ALPHA_THRESHOLD,
    _id,
    _require,
    infer_blocks,
    load_current_parameters,
    verify_snapshot,
)


def load_oracle_blocks(scene) -> dict[int, tuple[dict, np.ndarray]]:
    """Load each current asset's parameters and final binding once."""
    snapshot = scene.snapshot
    ids = sorted(int(row['submap_id']) for row in snapshot.document['entries']
                 if row['availability'] == 'current')
    _require(1 <= len(ids) <= 32 and len(set(ids)) == len(ids),
             'Oracle needs one to 32 distinct current submaps')
    blocks = {}
    for submap_id in ids:
        row, parameters = load_current_parameters(snapshot, submap_id)
        pose = np.asarray(row['binding']['parent_from_submap'], dtype='f8').reshape(4, 4)
        blocks[submap_id] = (parameters, pose)
    verify_snapshot(snapshot)
    return blocks


class PairCoverageOracle:
    """Keep one camera and the local parameters needed to stream its renders."""

    def __init__(self, blocks, camera, device, renderer=infer_blocks):
        _require(1 <= len(blocks) <= 32, 'Oracle submap count exceeds its budget')
        _require(type(camera.width) is int and type(camera.height) is int and
                 camera.width > 0 and camera.height > 0 and
                 camera.width * camera.height <= 1_000_000,
                 'Oracle camera exceeds its pixel budget')
        self.camera = camera
        self.device = device
        self.renderer = renderer
        self.blocks = {}
        for submap_id, (parameters, parent_from_submap) in blocks.items():
            _id(submap_id)
            _require(1 <= len(parameters['means']) <= 10_000,
                     'Oracle submap exceeds the Gaussian budget')
            self.blocks[submap_id] = (
                submap_id, parameters, camera.camera_from_parent @ parent_from_submap)

    def render(self, pair) -> dict:
        """Return the real joint render of the chosen IDs, or a black empty view."""
        ids = sorted(_id(submap_id) for submap_id in pair)
        _require(len(ids) <= 2 and len(set(ids)) == len(ids) and
                 all(submap_id in self.blocks for submap_id in ids),
                 'Oracle selection must contain at most two distinct current submaps')
        if not ids:
            shape = (self.camera.height, self.camera.width)
            return dict(rgb=np.zeros((*shape, 3), dtype='f4'),
                        alpha=np.zeros(shape, dtype='f4'),
                        depth_m=np.zeros(shape, dtype='f4'),
                        gaussian_count=0)
        return self.renderer([self.blocks[submap_id] for submap_id in ids],
                             self.camera.K, self.camera.width, self.camera.height,
                             self.device)

    def score_all(self) -> dict[tuple[int, int], int]:
        """Measure unordered pairs and keep only their exact covered pixel counts."""
        return {pair: int(np.count_nonzero(self.render(pair)['alpha'] >= _ALPHA_THRESHOLD))
                for pair in combinations(sorted(self.blocks), 2)}

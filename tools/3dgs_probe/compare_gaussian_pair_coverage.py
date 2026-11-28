#!/usr/bin/env python3
"""Compare bounded free-camera selection with actual two-block coverage."""

import argparse
from contextlib import suppress
import importlib.metadata
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np

from gaussian_coverage_selection import build_sketches, select_coverage_pair
from gaussian_pair_oracle import PairCoverageOracle, load_oracle_blocks
from gaussian_state import _digest, _open_file
from joint_renderer import _ALPHA_THRESHOLD, _require, verify_snapshot
from render_gaussian_map import _exclusive_write, _json_bytes, _new_output, _sources_report
from render_gaussian_view import load_camera, load_scene, rank_candidates


def _read_camera(path, snapshot):
    with _open_file(path, 16 * 1024) as stream:
        digest = _digest(stream)
    camera = load_camera(path, snapshot)
    with _open_file(path, 16 * 1024) as stream:
        _require(digest == _digest(stream), 'Camera changed during validation')
    return path, digest, camera


def _coverage(render):
    return render['alpha'] >= _ALPHA_THRESHOLD


def _transition(render_pair, old, new):
    if old is None:
        return None
    current = render_pair(new)
    reference = render_pair(old)
    covered, prior = _coverage(current), _coverage(reference)
    common = covered & prior
    lost = int(np.count_nonzero(prior & ~covered))
    gained = int(np.count_nonzero(covered & ~prior))
    rgb_error = (float(np.mean(np.abs(current['rgb'][common] - reference['rgb'][common]),
                               dtype=np.float64)) if common.any() else None)
    return dict(changed=old != new, removed_ids=sorted(set(old) - set(new)),
                added_ids=sorted(set(new) - set(old)), lost_pixels=lost,
                gained_pixels=gained, xor_pixels=lost + gained,
                xor_fraction=(lost + gained) / covered.size,
                common_covered_rgb_mae=rgb_error)


def _compare_view(scene, record, selector, blocks, sketches, device, previous, contact, row):
    path, digest, camera = record
    pixels = camera.width * camera.height
    started = perf_counter()
    ranked = rank_candidates(scene, camera, selector)
    baseline_order = [int(entry['submap_id']) for entry in ranked]
    baseline = tuple(sorted(baseline_order[:2]))
    baseline_ms = 1e3 * (perf_counter() - started)
    started = perf_counter()
    proxy = select_coverage_pair(sketches, camera, baseline_order)
    proxy_ms = 1e3 * (perf_counter() - started)
    oracle = PairCoverageOracle(blocks, camera, device)
    started = perf_counter()
    pairs = oracle.score_all()
    _require(len(pairs) == len(blocks) * (len(blocks) - 1) // 2,
             'Oracle did not enumerate all two-submap combinations')
    singletons = {(key,): int(np.count_nonzero(_coverage(oracle.render((key,))))) for key in sorted(blocks)}
    scores = {(): 0, **singletons, **pairs}
    best = min(scores, key=lambda pair: (-scores[pair], pair))
    oracle_seconds = perf_counter() - started
    maximum = scores[best]
    rendered = {}

    def render_pair(pair):
        if pair not in rendered:
            rendered[pair] = oracle.render(pair)
            _require(int(np.count_nonzero(_coverage(rendered[pair]))) == scores[pair],
                     'Repeated pair rendering changed coverage')
        return rendered[pair]

    selections = dict(baseline=baseline, proxy=proxy, oracle=best)
    results = {}
    for name, ids in selections.items():
        results[name] = dict(ids=list(ids), covered_pixels=scores[ids],
                             coverage_fraction=scores[ids] / pixels,
                             regret_pixels=maximum - scores[ids])
    for name, elapsed in (('baseline', baseline_ms), ('proxy', proxy_ms)):
        results[name]['selection_ms'] = elapsed
        results[name]['transition'] = _transition(render_pair, previous.get(name), selections[name])
    if contact is not None:
        _add_images(contact, row, path.stem, {name: (ids, render_pair(ids)['rgb'])
                                               for name, ids in selections.items()})
    receipt = dict(label=path.stem, camera=str(path), camera_sha256=digest, image_pixels=pixels,
                   selection=results, baseline_rank_ids=baseline_order,
                   pair_counts=[[a, b, count] for (a, b), count in pairs.items()],
                   singleton_counts=[[key[0], count] for key, count in singletons.items()],
                   oracle_ties=sum(count == maximum for count in scores.values()),
                   oracle_seconds=oracle_seconds)
    return receipt, selections


def _add_images(contact, row, label, renders):
    from PIL import Image, ImageDraw

    draw = ImageDraw.Draw(contact)
    for column, (name, (ids, rgb)) in enumerate(renders.items()):
        pixels = np.rint(np.clip(rgb, 0, 1) * 255).astype(np.uint8)
        image = Image.fromarray(pixels)
        image.thumbnail((240, 192))
        x, y = column * 240, row * 212
        draw.text((x + 3, y + 3), f'{label}  {name}  {",".join(map(str, ids))}', fill='white')
        contact.paste(image, (x, y + 20))


def _summary(records):
    result = {}
    for name in ('baseline', 'proxy', 'oracle'):
        views = [record['selection'][name] for record in records]
        coverage = [view['coverage_fraction'] for view in views]
        regret = [view['regret_pixels'] / record['image_pixels'] for view, record in zip(views, records)]
        summary = dict(mean_coverage_fraction=float(np.mean(coverage)),
                       minimum_coverage_fraction=min(coverage),
                       mean_regret_fraction=float(np.mean(regret)))
        if name != 'oracle':
            times = [view['selection_ms'] for view in views]
            transitions = [view['transition'] for view in views if view['transition'] is not None]
            summary.update(
                median_selection_ms=float(np.median(times)), p95_selection_ms=float(np.percentile(times, 95)),
                transition_count=len(transitions), pair_switches=sum(item['changed'] for item in transitions),
                replaced_blocks=sum(len(item['removed_ids']) for item in transitions),
                mean_switch_xor_fraction=float(np.mean([item['xor_fraction'] for item in transitions]))
                if transitions else None,
                max_switch_xor_fraction=max((item['xor_fraction'] for item in transitions), default=None))
        result[name] = summary
    deltas = [item['selection']['proxy']['coverage_fraction'] - item['selection']['baseline']['coverage_fraction']
              for item in records]
    losses = []
    combined_ms = []
    for record in records:
        baseline, proxy = (record['selection'][name] for name in ('baseline', 'proxy'))
        combined_ms.append(baseline['selection_ms'] + proxy['selection_ms'])
        if 100 * (baseline['covered_pixels'] - proxy['covered_pixels']) > 3 * record['image_pixels']:
            losses.append(record['label'])
    result['comparison'] = dict(minimum_gain_fraction=min(deltas), maximum_gain_fraction=max(deltas),
                                views_losing_more_than_3pp=losses,
                                median_baseline_plus_proxy_ms=float(np.median(combined_ms)))
    return result


def run(args):
    import torch
    from PIL import Image
    from online_model import checked_cuda_device

    output = _new_output(args.map_directory, args.keyframes, args.output)
    paths = [path.resolve(strict=True) for path in args.camera]
    empty_path = args.empty_camera.resolve(strict=True) if args.empty_camera is not None else None
    _require(1 <= len(paths) <= 32 and len(set(paths)) == len(paths) and empty_path not in paths,
             'Expected one to 32 distinct trajectory cameras and a separate optional empty camera')
    scene = load_scene(args.map_directory, args.keyframes)
    camera_paths = paths if empty_path is None else paths + [empty_path]
    loaded = [_read_camera(path, scene.snapshot) for path in camera_paths]
    cameras = loaded[:len(paths)]
    blocks = load_oracle_blocks(scene)
    started = perf_counter()
    sketches = build_sketches(blocks)
    sketch_ms = 1e3 * (perf_counter() - started)
    select_coverage_pair(sketches, cameras[0][2], sorted(blocks))
    selector = args.selector_executable.resolve(strict=True)
    with _open_file(selector, 64 * 1024 * 1024) as stream:
        selector_digest = _digest(stream)
    device = checked_cuda_device()
    torch.set_num_threads(1)
    contact = Image.new('RGB', (720, 212 * len(paths)))
    receipts = []
    previous = {}
    for row, record in enumerate(cameras):
        receipt, previous = _compare_view(scene, record, selector, blocks, sketches, device,
                                          previous, contact, row)
        receipts.append(receipt)
        print(f"{receipt['label']}: " + ', '.join(
            f"{name} {selection['ids']} {selection['coverage_fraction']:.1%}"
            for name, selection in receipt['selection'].items()), flush=True)
    empty = None
    if empty_path is not None:
        empty, _ = _compare_view(scene, loaded[-1], selector, blocks, sketches, device, {}, None, 0)
        _require(all(not selection['ids'] and selection['covered_pixels'] == 0
                     for selection in empty['selection'].values()), 'Empty camera produced nonempty results')
    report = dict(schema=1, kind='livo_atlas.gaussian_pair_coverage_study', status='passed',
                  sources=_sources_report(scene.snapshot), source_block_count=len(blocks),
                  **{field: scene.snapshot.document[field]
                     for field in ('session_id', 'map_sequence', 'pose_version', 'parent_frame')},
                  alpha_threshold=_ALPHA_THRESHOLD, selector_sha256=selector_digest,
                  budgets=dict(max_blocks=2, max_gaussians=20_000),
                  software=dict(python=sys.version.split()[0], numpy=np.__version__,
                                torch=str(torch.__version__), cuda=torch.version.cuda,
                                gsplat=importlib.metadata.version('gsplat'),
                                gpu=torch.cuda.get_device_name(device)),
                  sketch_build_ms=sketch_ms, views=receipts, empty_view=empty,
                  summary=_summary(receipts))
    with TemporaryDirectory(prefix='.gaussian-pair-study-', dir=output.parent) as directory:
        staging = Path(directory) / 'result'
        staging.mkdir(mode=0o700)
        contact.save(staging / 'contact.png')
        with (staging / 'contact.png').open('rb') as stream:
            report['contact_sha256'] = _digest(stream)
        _exclusive_write(staging / 'report.json', _json_bytes(report, 2 * 1024 * 1024))
        verify_snapshot(scene.snapshot)
        for path, expected, _ in loaded:
            with _open_file(path, 16 * 1024) as stream:
                _require(_digest(stream) == expected, 'Camera source changed')
        with _open_file(selector, 64 * 1024 * 1024) as stream:
            _require(_digest(stream) == selector_digest, 'Native selector changed during the study')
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
    for name in ('map-directory', 'keyframes', 'selector-executable', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--camera', type=Path, action='append', required=True)
    parser.add_argument('--empty-camera', type=Path)
    try:
        run(parser.parse_args(argv))
    except Exception as error:
        print(f'{type(error).__name__}: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""Streaming summaries for the shared GLOG timing protocol; no ROS/NumPy."""

from bisect import bisect_left
import math
import re
from statistics import median

try:
    from .mapping_log import read_timing_records
except ImportError:
    from mapping_log import read_timing_records


STAGE = re.compile(r'livo_atlas timing stage=(\w+) seconds=(\S+)')
FRONTEND = re.compile(
    r'livo_atlas update kind=(lio|vio) frontend_process_seconds=(\S+)')
CACHE_FIELDS = {'submap', 'pose_version', 'reader_reset', 'built',
                'cloud_reads', 'evictions', 'resident_submaps'}
FRONTEND_CONFIG = re.compile(
    r'frontend\.openmp_threads=(\S+) openmp_available=(true|false)(?=$|[\s,])')
POSE_GRAPH_CONFIG = re.compile(r'pose_graph\.num_background_threads=(\S+)')
HOST_STAGES = {'image_queue_residence', 'lidar_preprocess', 'vio_state_estimation'}


def summarize(values):
    values = sorted(values)
    if not values:
        return {'count': 0, 'total': 0}

    def percentile(fraction):
        position = (len(values) - 1) * fraction
        lower = int(position)
        upper = min(lower + 1, len(values) - 1)
        return values[lower] + (values[upper] - values[lower]) * (position - lower)

    return dict(count=len(values), total=sum(values), p50=percentile(.5),
                p95=percentile(.95), p99=percentile(.99), max=values[-1])


def _host_timeline(records, capture, host_metrics):
    if capture['format'] != 'buffered':
        raise ValueError('Host alignment requires timestamped stage timing')
    if (not isinstance(host_metrics, dict) or host_metrics.get('schema_version') != 1
            or host_metrics.get('clock') != 'monotonic'
            or not isinstance(host_metrics.get('samples'), list)):
        raise ValueError('Invalid monotonic host metrics report')
    samples = host_metrics['samples']
    timestamps = []
    for sample in samples:
        time_ns = sample.get('time_ns') if isinstance(sample, dict) else None
        if (type(time_ns) is not int or time_ns < 0
                or (timestamps and time_ns <= timestamps[-1])):
            raise ValueError('Host sample timestamps must be strictly increasing nanoseconds')
        timestamps.append(time_ns)

    values = [{} for _ in samples[1:]]
    outside_counts = {}
    all_stages = {}
    for record in records:
        stage = record.get('stage')
        kind = record['kind']
        if stage == 'frontend_update_total' and kind in ('lio', 'vio'):
            stage = kind + '_update_total'
        elif stage not in HOST_STAGES:
            continue
        all_stages.setdefault(stage, []).append(record['seconds'])
        end = bisect_left(timestamps, record['time_ns'])
        if end == 0 or end == len(timestamps):
            outside_counts[stage] = outside_counts.get(stage, 0) + 1
        else:
            values[end - 1].setdefault(stage, []).append(record['seconds'])

    windows = []
    for start, host, stages in zip(timestamps, samples[1:], values):
        summary = {stage: dict(count=len(durations), p50=median(durations),
                               max=max(durations))
                   for stage, durations in stages.items()}
        windows.append(dict(start_ns=start, host=host, stages_seconds=summary))
    return dict(stages_seconds={stage: summarize(durations)
                               for stage, durations in all_stages.items()},
                windows=windows, outside_counts=outside_counts)


def analyze_lines(lines, host_metrics=None):
    stages, frontend = {}, {}
    configuration = dict(frontend=[], pose_graph=[])
    cache = dict(requests=0, builds=0, hits=0, cloud_reads=0, evictions=0,
                 reader_resets=0, max_resident_submaps=0)

    def append(destination, match):
        name, token = match.groups()
        value = float(token)
        if not math.isfinite(value) or value < 0:
            raise ValueError('Invalid timing sample: ' + token)
        destination.setdefault(name, []).append(value)

    def inspect_lines():
        for line in lines:
            if 'frontend.openmp_threads=' in line:
                match = FRONTEND_CONFIG.search(line)
                if not match:
                    raise ValueError('Invalid frontend thread configuration')
                count = int(match[1])
                if count <= 0:
                    raise ValueError('Invalid frontend thread budget')
                value = dict(openmp_threads=count, openmp_available=match[2] == 'true')
                if value not in configuration['frontend']:
                    configuration['frontend'].append(value)
            if 'pose_graph.num_background_threads=' in line:
                match = POSE_GRAPH_CONFIG.search(line)
                if not match or int(match[1]) <= 0:
                    raise ValueError('Invalid pose graph thread budget')
                value = dict(background_threads=int(match[1]))
                if value not in configuration['pose_graph']:
                    configuration['pose_graph'].append(value)
            match = STAGE.search(line)
            if match:
                # Preserve the stricter legacy analyzer's duration validation.
                append(stages, match)
            match = FRONTEND.search(line)
            if match:
                append(frontend, match)
            if 'livo_atlas loop_geometry_cache ' in line:
                fields = {k: int(v) for k, v in re.findall(r'(\w+)=(\d+)', line)}
                if not CACHE_FIELDS <= fields.keys():
                    raise ValueError('Incomplete geometry cache record')
                if fields['built'] not in (0, 1) or fields['reader_reset'] not in (0, 1):
                    raise ValueError('Invalid cache boolean')
                cache['requests'] += 1
                cache['builds'] += fields['built']
                cache['hits'] += 1 - fields['built']
                cache['reader_resets'] += fields['reader_reset']
                cache['cloud_reads'] += fields['cloud_reads']
                cache['evictions'] += fields['evictions']
                cache['max_resident_submaps'] = max(
                    cache['max_resident_submaps'], fields['resident_submaps'])
            yield line

    records, capture = read_timing_records(inspect_lines())
    if capture['errors']:
        raise ValueError('; '.join(capture['errors']))
    if not stages and not frontend:
        raise ValueError('No recognized timing samples')
    report = dict(schema_version=1,
                  stages={k: summarize(v) for k, v in stages.items()},
                  frontend={k: summarize(v) for k, v in frontend.items()},
                  stage_timing_capture=capture,
                  thread_configuration=configuration,
                  cache=cache)
    if host_metrics is not None:
        report['host_timeline'] = _host_timeline(records, capture, host_metrics)
    return report

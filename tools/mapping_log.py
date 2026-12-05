"""Read captured LIVO logs from either ROS runner."""

import math
import re


_GLOG_PREFIX = re.compile(r'^([IWEF])\d{4}(?:\d{4})? \d{2}:\d{2}:\d{2}\.\d{6}\s+')
_FRONTEND_UPDATE = re.compile(
    r'\blivo_atlas update kind=(lio|vio) frontend_process_seconds=(\S+)'
    r'(?: ros_published=([01]))?')
_LEGACY_DURATION = re.compile(r'\|\s*Current Total Time\s*\|\s*([0-9.eE+-]+)')
_STAGE_TIMING = re.compile(r'\blivo_atlas timing stage=([a-zA-Z0-9_]+) seconds=(\S+)')
_LIO_ITERATIONS = re.compile(r'\blivo_atlas lio_estimation iterations=(\d+)\b')
_TIMING_METADATA = re.compile(
    r'time_ns=(\d+) sequence=(\d+) update_id=(\d+) kind=(lio|vio|none)')
_TIMING_BUFFER = re.compile(
    r'\blivo_atlas timing_buffer capacity=(\d+) recorded=(\d+) dropped=(\d+)\s*$')
_BUFFER_PEAK = re.compile(
    r'\blivo_atlas sensor_buffer_peak queue=([a-z_]+) count=(\d+) span_s=(\d+(?:\.\d+)?)')
_PATH_LIMIT = re.compile(r'\blivo_atlas frontend ready path_max_poses=([1-9]\d*)\b')
_INPUT_COUNTS = re.compile(r'\blivo_atlas inputs: lidar=(\d+) imu=(\d+) image=(\d+)')
_SENSOR_INPUT = re.compile(r'\blivo_atlas sensor_input sensor=(\w+) ((?:\w+=\d+ ?)+)')


def glog_severity(line):
    match = _GLOG_PREFIX.match(line)
    return match[1] if match else None


def read_node_logs(output):
    stdout = (output / 'node.log').read_text(errors='replace')
    stderr = output / 'node-stderr.log'
    return stdout, stderr.read_text(errors='replace') if stderr.is_file() else ''


def read_mapping_log(output):
    merged = output / 'mapping.log'
    if merged.is_file():
        return merged.read_text(errors='replace')
    return '\n'.join(read_node_logs(output))


def read_path_max_poses(log):
    match = _PATH_LIMIT.search(log)
    return int(match.group(1)) if match else None


def read_input_counts(log, topics):
    match = _INPUT_COUNTS.search(log)
    if not match:
        return {}
    counts = dict(zip(('lidar', 'imu', 'image'), map(int, match.groups())))
    return {topic: counts[sensor] for sensor, topic in topics.items()}


def read_sensor_input_stats(log):
    return {sensor: {name: int(value) for name, value in re.findall(r'(\w+)=(\d+)', fields)}
            for sensor, fields in _SENSOR_INPUT.findall(log)}


def _append_seconds(samples, value):
    try:
        seconds = float(value)
    except ValueError:
        return
    if math.isfinite(seconds) and seconds >= 0:
        samples.append(seconds)


def summarize_timings(samples, np):
    summary = {}
    for stage, values in samples.items():
        if not values:
            continue
        p50, p95, p99 = (float(value) for value in np.percentile(values, [50, 95, 99]))
        summary[stage] = dict(count=len(values), p50=p50, median=p50,
                              p95=p95, p99=p99, max=max(values))
    return summary


def summarize_frontend_updates(log, np):
    counts = {'lio': 0, 'vio': 0}
    samples = {kind: [] for kind in counts}
    updates = _FRONTEND_UPDATE.findall(log)
    if updates:
        for kind, value, _ in updates:
            counts[kind] += 1
            _append_seconds(samples[kind], value)
    else:
        kind = None
        for line in log.splitlines():
            if 'LIO Mapping Time' in line:
                kind = 'lio'
                counts[kind] += 1
            elif 'VIO Time' in line:
                kind = 'vio'
                counts[kind] += 1
            match = _LEGACY_DURATION.search(line)
            if match and kind is not None:
                _append_seconds(samples[kind], match.group(1))
    return counts, summarize_timings(samples, np)


def count_published_updates(log, counts):
    published = counts.copy()
    for kind, _, flag in _FRONTEND_UPDATE.findall(log):
        if flag == '0':
            published[kind] -= 1
    return published


def read_timing_records(log_or_lines):
    """Return raw stage/iteration records and the integrity of buffered batches.

    Legacy logs remain readable, with complete=None and format=legacy_unknown.
    New records require a matching batch footer even if the log ended cleanly.
    """
    lines = log_or_lines.splitlines() if isinstance(log_or_lines, str) else log_or_lines
    records, errors = [], []
    buffered = False
    legacy = False
    pending = batches = recorded = dropped = 0
    previous_sequence = 0
    update_kinds = {}
    for line_number, line in enumerate(lines, 1):
        if 'livo_atlas timing_buffer' in line:
            buffered = True
            footer = _TIMING_BUFFER.search(line)
            if not footer:
                errors.append(f'Invalid timing buffer footer at line {line_number}')
                continue
            capacity, count, lost = map(int, footer.groups())
            batches += 1
            recorded += count
            dropped += lost
            if count != pending:
                errors.append(f'Timing batch recorded={count}, observed={pending}')
            if count > capacity:
                errors.append(f'Timing batch recorded={count} exceeds capacity={capacity}')
            if lost:
                errors.append(f'Timing capture dropped={lost}')
            pending = 0
            continue
        stage = _STAGE_TIMING.search(line)
        iterations = _LIO_ITERATIONS.search(line)
        if not stage and not iterations:
            if 'livo_atlas timing ' in line or 'livo_atlas lio_estimation ' in line:
                buffered = True
                pending += 1
                errors.append(f'Invalid timing record at line {line_number}')
            continue
        match = stage or iterations
        suffix = line[match.end():].strip()
        record = dict(stage=stage[1], seconds=None) if stage else dict(iterations=int(iterations[1]))
        if stage:
            try:
                seconds = float(stage[2])
                if math.isfinite(seconds) and seconds >= 0:
                    record['seconds'] = seconds
            except ValueError:
                pass
        if suffix:
            buffered = True
            pending += 1
            metadata = _TIMING_METADATA.fullmatch(suffix)
            if not metadata:
                errors.append(f'Invalid timing metadata at line {line_number}')
                continue
            time_ns, sequence, update_id = map(int, metadata.groups()[:3])
            kind = metadata[4]
            record.update(time_ns=time_ns, sequence=sequence, update_id=update_id, kind=kind)
            if (update_id == 0) != (kind == 'none'):
                errors.append(f'Invalid timing update association at line {line_number}')
            if iterations and kind != 'lio':
                errors.append(f'Invalid LIO iteration association at line {line_number}')
            if update_id and update_kinds.setdefault(update_id, kind) != kind:
                errors.append(f'Conflicting timing kinds for update_id={update_id}')
            if sequence != previous_sequence + 1:
                errors.append(f'Non-contiguous timing sequence={sequence}, expected={previous_sequence + 1}')
            previous_sequence = sequence
            if stage and record['seconds'] is None:
                errors.append(f'Invalid timing seconds at line {line_number}')
        else:
            legacy = True
            record.update(time_ns=None, sequence=None, update_id=None, kind=None)
        if not stage or record['seconds'] is not None:
            records.append(record)
    if buffered:
        if pending:
            errors.append(f'Missing timing buffer footer for {pending} records')
        if legacy:
            errors.append('Mixed legacy and buffered timing records')
    capture = dict(format='buffered' if buffered else ('legacy_unknown' if legacy else 'none'),
                   complete=not errors if buffered else None,
                   recorded=recorded if buffered else len(records),
                   dropped=dropped if buffered else None, batches=batches, errors=errors)
    return records, capture


def _require_timing_capture(capture):
    if capture['errors']:
        raise ValueError('; '.join(capture['errors']))


def read_timing_updates(log_or_lines):
    """Return updates with kind, stages, iterations and original metadata records.

    Buffered records are grouped by update_id; background update_id=0 is omitted.
    The legacy fallback uses the original live-kind/synchronization ordering
    for core frontend and lio_* stages; old background samples lack association.
    Incomplete captures and ambiguous update records raise ValueError.
    """
    lines = list(log_or_lines.splitlines() if isinstance(log_or_lines, str) else log_or_lines)
    records, capture = read_timing_records(lines)
    _require_timing_capture(capture)
    updates = {}

    def append(update, record):
        update['records'].append(record)
        if 'stage' in record:
            stage = record['stage']
            if stage in update['stages']:
                raise ValueError('Duplicate update timing stage: ' + stage)
            update['stages'][stage] = record['seconds']
        else:
            if update['iterations'] is not None:
                raise ValueError('Duplicate LIO iteration record')
            update['iterations'] = record['iterations']

    if capture['format'] == 'buffered':
        for record in records:
            update_id = record['update_id']
            if not update_id:
                continue
            update = updates.setdefault(update_id, dict(update_id=update_id, kind=record['kind'],
                                                        stages={}, iterations=None, records=[]))
            if update['kind'] != record['kind']:
                raise ValueError(f'Conflicting timing kinds for update_id={update_id}')
            append(update, record)
        return [updates[key] for key in sorted(updates)]
    current, pending_kind = None, None
    record_index = 0
    for line in lines:
        kind = _FRONTEND_UPDATE.search(line)
        if kind:
            if pending_kind is not None:
                raise ValueError('Legacy frontend updates lack synchronization timing')
            pending_kind = kind[1]
        stage = _STAGE_TIMING.search(line)
        iterations = _LIO_ITERATIONS.search(line)
        if not stage and not iterations:
            continue
        # Legacy invalid durations were historically omitted from summaries.
        if stage:
            try:
                seconds = float(stage[2])
            except ValueError:
                continue
            if not math.isfinite(seconds) or seconds < 0:
                continue
        record = records[record_index]
        record_index += 1
        if stage and stage[1] == 'synchronization':
            current = None
            if pending_kind is not None:
                update_id = len(updates) + 1
                current = dict(update_id=update_id, kind=pending_kind, stages={}, iterations=None, records=[])
                updates[update_id] = current
            pending_kind = None
        legacy_frontend_stage = stage and (stage[1].startswith('lio_') or stage[1] in (
            'synchronization', 'frontend_process', 'cloud_colorization',
            'frontend_export', 'frontend_update_total'))
        if current is not None and (iterations or legacy_frontend_stage):
            append(current, record)
    if pending_kind is not None:
        raise ValueError('Legacy frontend update lacks synchronization timing')
    return list(updates.values())


def summarize_stage_timing_capture(log, np):
    """Return (stage statistics, buffer peaks, capture); failed captures have no statistics."""
    records, capture = read_timing_records(log)
    samples = {}
    for record in records:
        if 'stage' in record:
            samples.setdefault(record['stage'], []).append(record['seconds'])
    peaks = {queue: dict(count=int(count), span_s=float(span))
             for queue, count, span in _BUFFER_PEAK.findall(log)}
    return ({} if capture['errors'] else summarize_timings(samples, np)), peaks, capture


def summarize_stage_timings(log, np):
    summary, peaks, capture = summarize_stage_timing_capture(log, np)
    _require_timing_capture(capture)
    return summary, peaks

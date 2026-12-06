#!/usr/bin/env python3
"""Summarize an existing node log without changing it."""

import argparse
import json
from pathlib import Path

try:
    from .timing_analysis import analyze_lines
except ImportError:
    from timing_analysis import analyze_lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--host-metrics', type=Path,
                        help='Align timestamped stages with a replay host-metrics.json')
    args = parser.parse_args()
    host_metrics = None
    if args.host_metrics is not None:
        host_metrics = json.loads(args.host_metrics.read_text())
        if not isinstance(host_metrics, dict):
            parser.error('--host-metrics requires a JSON report object')
    with args.log.open(errors='replace') as stream:
        report = analyze_lines(stream, host_metrics=host_metrics)
    report['log'] = str(args.log.resolve())
    if args.host_metrics is not None:
        report['host_metrics'] = str(args.host_metrics.resolve())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()

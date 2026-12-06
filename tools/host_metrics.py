"""Low-rate Linux host observations for a replay's actual CPU affinity."""

from pathlib import Path


SAMPLE_INTERVAL_NS = 1_000_000_000


def _read_text(path):
    try:
        return path.read_text(encoding='utf-8').strip()
    except (OSError, UnicodeError):
        return ''


def _read_integer(path):
    try:
        return int(_read_text(path))
    except ValueError:
        return None


def _read_cpu_counters(path, cpus):
    counters = {}
    for line in _read_text(path).splitlines():
        fields = line.split()
        if not fields or not fields[0].startswith('cpu'):
            continue
        cpu = fields[0][3:]
        if cpu not in cpus or len(fields) < 5:
            continue
        try:
            # Guest ticks are already included in user and nice ticks.
            ticks = tuple(map(int, fields[1:9]))
        except ValueError:
            continue
        if all(tick >= 0 for tick in ticks):
            counters[cpu] = ticks
    return counters


def _busy_fraction(previous, current):
    if previous is None or current is None or len(previous) != len(current):
        return None
    delta = [last - first for first, last in zip(previous, current)]
    total = sum(delta)
    if total <= 0 or any(tick < 0 for tick in delta):
        return None
    return (total - sum(delta[3:5])) / total


class HostMetricsSampler:
    def __init__(self, cpus, sys_root=Path('/sys'), proc_stat=Path('/proc/stat')):
        self._proc_stat = proc_stat
        self._frequency_paths = {
            str(cpu): sys_root / f'devices/system/cpu/cpu{cpu}/cpufreq/scaling_cur_freq'
            for cpu in sorted(set(cpus))
        }
        try:
            zones = sorted((sys_root / 'class/thermal').glob('thermal_zone*'))
        except OSError:
            zones = []
        self._temperature_paths = {}
        for zone in zones:
            label = _read_text(zone / 'type')
            name = f'{zone.name}/{label}' if label else zone.name
            self._temperature_paths[name] = zone / 'temp'
        self._previous_counters = {}
        self._samples = []

    def sample(self, time_ns):
        if self._samples and time_ns - self._samples[-1]['time_ns'] < SAMPLE_INTERVAL_NS:
            return
        counters = _read_cpu_counters(self._proc_stat, self._frequency_paths)
        readings = {}
        for cpu, path in self._frequency_paths.items():
            frequency = _read_integer(path)
            readings[cpu] = {
                'frequency_khz': frequency if frequency is not None and frequency > 0 else None,
                'busy_fraction': _busy_fraction(self._previous_counters.get(cpu),
                                                counters.get(cpu)),
            }
        temperatures = {}
        for name, path in self._temperature_paths.items():
            millidegrees = _read_integer(path)
            if millidegrees is not None:
                temperatures[name] = millidegrees / 1000
        self._previous_counters = counters
        self._samples.append(dict(time_ns=time_ns, cpus=readings,
                                  temperatures_c=temperatures))

    def report(self):
        return dict(schema_version=1, clock='monotonic',
                    sample_interval_ns=SAMPLE_INTERVAL_NS, samples=self._samples)

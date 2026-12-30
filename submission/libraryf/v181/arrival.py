"""Audit subscriber tail gaps using sensor time + strictly interior CPU samples.

Samples are coarse, cumulative process CPU time is quantized and running threads
may exit. A flat span is evidence only, not an attribution to the scheduler or IO.
Input roots point to fresh replay trees, not the published aggregate CSVs.
"""
import argparse
import csv
import gzip
import json
from pathlib import Path


def read_csv(path):
    op = gzip.open if path.suffix == '.gz' else open
    with op(path, 'rt') as f:
        return list(csv.DictReader(f))


def largest_flat(samples):
    peak = 0
    for j, s in enumerate(samples):
        if not j or float(s['cpu_s']) != float(samples[j-1]['cpu_s']):
            start = int(s['monotonic_ns'])
        peak = max(peak, int(s['monotonic_ns']) - start)
    return peak / 1e6


def audit(tag, name, directory, proc=None):
    stream = read_csv(directory/'observations.csv.gz')
    cpus = read_csv(directory/'cpu.csv')
    play = json.loads((directory/'player.json').read_text())
    host = [int(s['host_ns']) for s in stream]
    sensor = [int(s['sensor_ns']) for s in stream]
    if len(host) < 2 or not all(a <= b for a, b in zip(host, host[1:])):
        raise ValueError('Missing or unordered receipts')
    gaps = [(t - h) / 1e6 for h, t in zip(host, host[1:])]
    excess = [v - (sensor[k+1] - sensor[k]) / 1e6 for k, v in enumerate(gaps)]
    slowest = gaps.index(max(gaps))
    largest = excess.index(max(excess))
    observ = read_csv(proc) if proc and proc.is_file() else []
    for k, v in enumerate(gaps):
        if v <= 500 and k not in (slowest, largest):
            continue
        sel = [s for s in cpus if host[k] < int(s['monotonic_ns']) < host[k+1]]
        events = [s for s in observ if host[k] < int(s['mono_ns']) < host[k+1]]

        def change(rows, key, scale=1):
            if len(rows) >= 2:
                return round((float(rows[-1][key]) - float(rows[0][key])) * scale, 4)
            return ''

        yield dict(version=tag, run=name, n_pose=len(host), left_index0=k,
                   elapsed_s=round((sensor[k]-sensor[0])/1e9, 6), peak=int(k == slowest),
                   max_excess=int(k == largest), over500=int(v > 500),
                   wall_ms=round(v, 6), sensor_ms=(sensor[k+1]-sensor[k])/1e6,
                   excess_ms=round(excess[k], 6), player_run_max_late_ms=play['late_max_ms'],
                   cpu_samples=len(sel), cpu_window_ms=change(sel, 'monotonic_ns', .000001),
                   cpu_ms=change(sel, 'cpu_s', 1e3), cpu_flat_ms=round(largest_flat(sel), 4) if len(sel) >= 2 else '',
                   hwm_gain_mib=change(sel, 'peak_kib', 1/1024),
                   proc_samples=len(events), proc_window_ms=change(events, 'mono_ns', .000001),
                   minflt=change(events, 'minflt'), majflt=change(events, 'majflt'),
                   proc_hwm_gain_mib=change(events, 'peak_kib', 1/1024),
                   swap_gain_mib=change(events, 'swap_kib', 1/1024),
                   live_thread_delta=change(events, 'threads'),
                   live_run_delta_ms=change(events, 'live_run_ns', .000001),
                   live_wait_delta_ms=change(events, 'live_wait_ns', .000001),
                   system_cpu_pressure_ms=change(events, 'cpu_some_us', .001),
                   system_memory_pressure_ms=change(events, 'mem_some_us', .001),
                   system_io_pressure_ms=change(events, 'io_some_us', .001))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('baseline', type=Path)
    ap.add_argument('candidate', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--extra', nargs=4, action='append', default=[], metavar=('VERSION','LABEL','RUN_DIR','PROC_GZ'))
    args = ap.parse_args()
    rows = []
    for tag, root in [('180', args.baseline), ('181', args.candidate)]:
        for run in ('workstation/online-1', 'workstation/online-4', 'library-live/online-4',
                    'repeat1/online-1', 'repeat4/online-4'):
            label = run.replace('/', '-') if run.startswith('workstation/') else run.split('/')[0]
            proc = root / (label + '.proc.csv.gz')
            rows.extend(audit(tag, run, root/'official'/run, proc))
        for mode in ('default', 'arena2'):
            rows.extend(audit(tag, 'library-'+mode, root/'profile'/mode/'library-live/online-4'))
    for tag, name, directory, proc in args.extra:
        rows.extend(audit(tag, name, Path(directory), Path(proc)))
    with args.out.open('w') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()

"""Paired LiDAR outages. Reject early stops and never score blocked exports as a fix."""
import csv
import json
import sys
from pathlib import Path

from score import faults, trace, logpath, metrics


# Fixed before the extra replays. A 39 s stride alternates the sign of the fault.
grid_seconds = tuple(range(40, 314, 39))


def read(folder, case, clean, injected, grid=False, outage=True):
    stem = 'deep' + case[4:]
    stop = int(case[4:])+15 if grid else int(faults[stem])
    path = folder / (case + '-' + str(stop) + '.gz')
    points, lines = trace(path)
    meta = json.loads(path.with_suffix('.json').read_text())
    code = meta['exitcode']
    if meta['test'] != case or len(points) != meta['frames'] or meta['limit_s'] != stop:
        raise ValueError('Unexpected trace ' + case)
    if outage and not (4.9 < meta['lidar_max_bag_gap_s'] < 5.3 and meta['imu_max_bag_gap_s'] < .1):
        raise ValueError('Expected a 5 s LiDAR-only outage ' + case)
    if not outage and (meta['omitted'] or meta['lidar_max_bag_gap_s'] > .5):
        raise ValueError('Expected uninterrupted input ' + case)
    if code not in (0, 1) or bool(meta['exported']) != (code == 0) or (
            code and 'Map export blocked by unresolved tracking' not in meta.get('tail','')):
        raise ValueError('Unexpected exit ' + case)
    events = [i for i, row in enumerate(lines) if row.startswith('GapInject ')]
    if len(events) != int(injected):
        raise ValueError('Wrong number of injection events ' + case)
    duration = points[-1][0] - points[0][0]
    end = stop if stop else clean[-1][0]-clean[0][0]
    full = abs(duration - end) <= 1.5
    after = lines[events[0]+1:] if injected else lines
    trials = [i for i,row in enumerate(after) if row.startswith('GapPlace ')]
    accepted = [i for i in trials if after[i].split()[6]=='1']
    resumed = bool(accepted) and any(row.startswith('History resume after ') for row in after[accepted[0]+1:])
    valid = full and not code and (not injected or resumed)
    errors = metrics(points, clean, 'self')
    result = dict(case=case, injected=int(injected), dropped=meta['omitted'],
                  max_lidar_gap_s=meta['lidar_max_bag_gap_s'], seconds=duration,
                  coverage=int(full), exitcode=code, exported=meta['exported'],
                  trials=len(trials), accepted=len(accepted), resumed=int(resumed),
                  within3=int(valid and errors['self_last'] <= 3),
                  within1=int(valid and errors['self_last'] <= 1),
                  self_peak=errors['self_peak'], self_last=errors['self_last'] if full else '',
                  mask=meta['mask'], sequence=meta['sequence'], config=meta['config'],
                  source=meta['src'])
    return {k:round(v,6) if isinstance(v,float) else v for k,v in result.items()}


def compare(clean_folder, first, second, grid=False, outage=True):
    clean = trace(logpath(clean_folder, 'clean'))[0]
    for sec in (grid_seconds if grid else (72,153,179,349)):
        match = None
        for prefix in (('loss','deep') if outage else ('deep',)):
            for version, folder in [('v172',first),('v173',second)]:
                row = read(folder,prefix+str(sec),clean,prefix=='deep',grid,outage)
                key = [row[k] for k in ('mask','sequence','config','dropped')]
                if match is not None and match != key:
                    raise ValueError('Cases are not paired at '+str(sec))
                match = key
                yield dict(version=version, **row)


if __name__ == '__main__':
    mode = sys.argv[4:]
    if len(sys.argv) < 4 or mode not in ([], ['--grid'], ['--grid-outage']):
        raise SystemExit('python3 outage.py PANEL GAP_BASE GAP_CURRENT [--grid | --grid-outage]')
    rows = list(compare(*map(Path, sys.argv[1:4]), grid=bool(mode), outage=mode!=['--grid']))
    out = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator='\n')
    out.writeheader()
    out.writerows(rows)

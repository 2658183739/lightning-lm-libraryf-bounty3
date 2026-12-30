"""Bracket slow Library F deliveries using sensor matches, never subtract different clocks."""
import argparse
import csv
import gzip
from pathlib import Path

from online_audit import seconds


def spans(version, tag, base):
    path = base / 'library-live/online-4'
    with gzip.open(path / 'observations.csv.gz', 'rt') as f:
        poses = [(int(r['host_ns']), int(r['sensor_ns'])) for r in csv.DictReader(f)]
    if len(poses) < 2:
        raise ValueError('No deliveries')
    ms = [(b[0]-a[0])/1e6 for a, b in zip(poses, poses[1:])]
    peak = ms.index(max(ms))
    previous, mapped, cloud = None, None, None
    idx = -1
    with gzip.open(path / 'details.gz', 'rt', errors='replace') as f:
        for line in f:
            if 'Odometry sample ' in line:
                stamp = float(line.split('Odometry sample ', 1)[1].split()[0])
                now = seconds(line)
                if idx >= 0 and (idx == peak or ms[idx] > 500):
                    if mapped is None:
                        raise ValueError('No map status in interval')
                    # glog is wall time. Record signed intervals, including clock corrections.
                    def delta(a, b):
                        if a is None or b is None:
                            return ''
                        d = b-a
                        return round((d+86400 if d < -43200 else d)*1e3, 3)
                    yield dict(version=version, mode=tag, left_index0=idx, peak=int(idx == peak),
                               elapsed_s=round((poses[idx][1]-poses[0][1])/1e9, 6),
                               subscriber_ms=round(ms[idx], 6),
                               sensor_ms=(poses[idx+1][1]-poses[idx][1])/1e6,
                               odometry_log_ms=delta(previous, now), map_log_ms=delta(previous, mapped),
                               map_to_cloud_ms=delta(mapped, cloud), cloud_to_pose_ms=delta(cloud, now),
                               late_lidar=late, wait_sync=wait, clouds=count)
                idx += 1
                if idx >= len(poses) or abs(poses[idx][1]/1e9 - stamp) > .00001:
                    raise ValueError('Missing, duplicated, or mismatched stamp')
                previous, mapped, cloud = now, None, None
                count = late = wait = 0
            elif idx >= 0:
                if '[ mapping ]:' in line:
                    if mapped is not None:
                        raise ValueError('Repeated map status')
                    mapped = seconds(line)
                elif 'get cloud at ' in line:
                    count += 1
                    if cloud is None:
                        cloud = seconds(line)
                elif 'Late lidar buffered ' in line:
                    late += 1
                elif 'Waiting for synchronized LiDAR/IMU input' in line:
                    wait += 1
    if idx+1 != len(poses) or min(ms) < 0:
        raise ValueError('Incomplete logging or host timestamps out of order')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for a in ('baseline', 'current', 'output'):
        cli.add_argument(a, type=Path)
    a = cli.parse_args()
    entries = []
    for v, root in (('180', a.baseline), ('181', a.current)):
        for mode in ('suite', 'default', 'arena2'):
            directory = root/'official' if mode == 'suite' else root/'profile'/mode
            entries.extend(spans(v, mode, directory))
    with a.output.open('x', newline='') as f:
        w = csv.DictWriter(f, list(entries[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(entries)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Observe only PoseStamped on an isolated localhost replay. Do not use wall time as a stopwatch."""
import bisect
import csv
import gzip
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time


def sample(domain, profiles, out, command):
    # Initialize the observer in exactly the kit's private DDS domain. Keep the
    # mapper/player environment unchanged. The observer neither controls them
    # nor adds a subscription to their high-bandwidth inputs.
    env = os.environ.copy()
    if env.get('ROS_LOCALHOST_ONLY') != '1' or not domain.isdigit() or out.exists():
        raise ValueError('Need a reserved local domain and fresh replay output')
    for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'FASTDDS_DEFAULT_PROFILES_FILE',
                'ROS_AUTOMATIC_DISCOVERY_RANGE'):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID=domain, RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(profiles.resolve(strict=True)),
                      ROS_LOG_DIR=str(out.parent / 'witness_logs'))
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=[])
    node = rclpy.create_node('libraryf_pose_witness', use_global_arguments=False)
    trace = []
    topic = '/lightning_slam/gravity_pose'

    def receive(msg):
        observed = time.monotonic_ns()
        stamp = msg.header.stamp
        p, q = msg.pose.position, msg.pose.orientation
        valid = (msg.header.frame_id == 'odom_gravity' and
                 all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)) and
                 abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) < .001)
        trace.append((observed, stamp.sec*1000000000 + stamp.nanosec, int(valid)))

    node.create_subscription(PoseStamped, topic, receive,
                             QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT))
    pub_max = 0
    try:
        with subprocess.Popen(command, env=env) as process:
            while process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.10)
                pub_max = max(pub_max, node.count_publishers(topic))
            if process.returncode:
                raise SystemExit(process.returncode)
            drain = time.monotonic() + .35
            while time.monotonic() < drain:
                rclpy.spin_once(node, timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    with gzip.open(out / 'observations.csv.gz', 'xt', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('host_ns', 'sensor_ns', 'pose_valid'))
        writer.writerows(trace)
    (out / 'witness.json').write_text(json.dumps({'max_publishers': pub_max, 'topic': topic}))


def compare(stamps, expected):
    # glog uses 16 significant decimal digits. Tolerate rounding only, never
    # pair a missing sample to a different frame or discard duplicate outputs.
    seen = set()
    for stamp in stamps:
        i = bisect.bisect_left(expected, stamp - 2000)
        if i < len(expected) and abs(stamp - expected[i]) <= 2000:
            seen.add(i)
    return len(expected) - len(seen), len(stamps) - len(seen)


def report(out):
    with gzip.open(out / 'observations.csv.gz', 'rt') as f:
        records = [tuple(map(int, row.values())) for row in csv.DictReader(f)]
    with gzip.open(out / 'details.gz', 'rt', errors='replace') as f:
        raw = [round(float(line.split('Gravity odometry ')[1].split()[0])*1e9)
               for line in f if 'Gravity odometry ' in line]
    if min(len(records), len(raw)) < 2:
        raise ValueError('Need both a live ROS pose stream and a matching estimator trace')
    witness = json.loads((out / 'witness.json').read_text())
    player = json.loads((out / 'player.json').read_text())
    start = player['start_monotonic']
    duration = player['duration']
    host, sensor, good = zip(*records)
    missing, extra = compare(sensor, sorted(raw))
    diff = lambda vals: [(b - a)*1e-6 for a, b in zip(vals, vals[1:])]
    dt, ds = diff(host), diff(sensor)
    k = dt.index(max(dt))
    # Exclude the first ten seconds and any partial tail. Keep the raw kit
    # wall-clock windows separately, including all of their original warnings.
    bins = [sum(start+i*10**10 <= h < start+(i+1)*10**10 for h in host)
            for i in range(1, int(duration//10))]
    q = lambda x, a: round(sorted(x)[math.ceil(len(x)*a)-1], 3)
    result = dict(witness, delivered=len(records), logged=len(raw), missing=missing, extra=extra,
                  invalid=len(good)-sum(good), nonpositive_sensor=sum(t<=0 for t in ds),
                  nonpositive_monotonic=sum(t<=0 for t in dt),
                  nonpositive_logged=sum(t<=0 for t in diff(raw)),
                  monotonic_p50_ms=q(dt,.50), monotonic_p95_ms=q(dt,.95),
                  monotonic_p99_ms=q(dt,.99), monotonic_max_ms=q(dt,1),
                  sensor_at_max_ms=round(ds[k],3), sensor_max_ms=q(ds,1),
                  over_500ms=sum(t>500 for t in dt), over_1000ms=sum(t>1000 for t in dt),
                  p99_excess_ms=q([h-s for h,s in zip(dt,ds)],.99),
                  max_excess_ms=q([h-s for h,s in zip(dt,ds)],1),
                  first_s=round((host[0]-start)*1e-9,5), last_s=round((host[-1]-start)*1e-9,5),
                  play_s=round(duration,5), interior_10s=len(bins),
                  min_per_10s=min(bins,default=None), max_per_10s=max(bins,default=None),
                  empty=sum(c==0 for c in bins))
    print(json.dumps(result))
    (out / 'delivery.json').write_text(json.dumps(result, indent=2)+'\n')
    if result['max_publishers'] != 1 or any(result[x] for x in (
            'invalid', 'missing', 'extra', 'nonpositive_logged', 'nonpositive_sensor',
            'nonpositive_monotonic', 'empty')):
        raise SystemExit('Review ROS delivery evidence in ' + str(out))


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == 'report':
        report(Path(sys.argv[2]))
    elif len(sys.argv) > 5 and sys.argv[1] == 'sample':
        sample(sys.argv[2], Path(sys.argv[3]), Path(sys.argv[4]), sys.argv[5:])
    else:
        raise SystemExit('Use replay.sh with LF_MEASURE_POSE=1 or watch_pose.py report RUN')

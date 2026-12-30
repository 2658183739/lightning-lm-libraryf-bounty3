#!/usr/bin/env python3
"""M20 endpoint geometry diagnostic. Offline only, needs genuine overlap.

Use an unmodified reference run for *short-window* deskew and coarse yaw.
Each direction fits alternating whole messages, then tests both query and
reference on the disjoint messages. No SLAM corrections use these results.
"""
import argparse
import csv
import gzip
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import PointCloud2


def load_trace(path):
    key = 'Odometry sample '
    with gzip.open(path, 'rt', errors='replace') as reader:
        poses = np.array([[float(v) for v in line.split(key, 1)[1].split()[:8]]
                          for line in reader if key in line])
    if (len(poses) < 10 or not np.isfinite(poses).all()
            or np.any(np.diff(poses[:, 0]) <= 0) or np.ptp(poses[:, 0]) < 5):
        raise ValueError(f'Invalid trace {path}')
    return poses


def clouds(db, poses, last):
    order = 'DESC' if last else 'ASC'
    rows = db.execute('SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
                      'WHERE t.name=? AND t.type=? ORDER BY m.timestamp ' + order + ' LIMIT 32',
                      ('/LIDAR/POINTS', 'sensor_msgs/msg/PointCloud2'))
    orient = Slerp(poses[:, 0], Rotation.from_quat(poses[:, 4:8]))
    result = []
    end = poses[-1 if last else 0, 0]
    for row in rows:
        msg = deserialize_message(row[0], PointCloud2)
        fields = {v.name: (v.offset, v.datatype) for v in msg.fields}
        if (msg.is_bigendian or msg.height != 1 or msg.point_step != 26 or
                [fields[k] for k in ('x', 'y', 'z', 'timestamp')] != [(0, 7), (4, 7), (8, 7), (18, 8)]):
            raise ValueError('Requires the M20 Pro recording and identity LiDAR extrinsics')
        xyz = np.ndarray((msg.width, 3), '<f4', msg.data, 0, (26, 4))
        times = np.ndarray(msg.width, '<f8', msg.data, 18, (26,))
        depth = np.linalg.norm(xyz, axis=1)
        valid = ((depth > 2.5) & (depth < 24.) & (np.abs(times-end) <= .8)
                 & (times >= poses[0, 0]) & (times <= poses[-1, 0]))
        if valid.sum() < 400:
            continue
        t = times[valid][::4]
        local = orient(t).apply(xyz[valid][::4])
        local += np.column_stack([np.interp(t, poses[:, 0], poses[:, i]) for i in range(1, 4)])
        if last:
            local = orient(end).inv().apply(local - poses[-1, 1:4])
        result.append(local)
    if len(result) < 6:
        raise ValueError('Need six or more scans per end')
    return result


def voxel(points, step):
    return points[np.unique(np.floor(points / step).astype('i4'), axis=0, return_index=True)[1]]


def register(target, query, yaw):
    # Robust point-to-plane ICP. Translation, roll and pitch start at zero.
    fixed = voxel(target, .09)
    tree = cKDTree(fixed)
    close = fixed[tree.query(fixed, k=15)[1]]
    delta = close - close.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(delta.transpose(0, 2, 1) @ delta)
    normals = vectors[:, :, 0]
    valid = (values[:, 0] < .10 * values[:, 1]) & (values[:, 1] > .002)
    source = voxel(query, .17)
    origin = np.zeros(3)
    rotation = Rotation.from_euler('z', yaw)
    for limit in [.90]*9 + [.42]*8 + [.23]*6 + [.13]*7:
        rotated = rotation.apply(source)
        dist, idx = tree.query(rotated + origin)
        use = (dist < limit) & valid[idx]
        if use.sum() < 80:
            raise ValueError('Insufficient overlap')
        n = normals[idx[use]]
        error = ((rotated[use] + origin - fixed[idx[use]]) * n).sum(axis=1)
        jac = np.column_stack([n, np.cross(rotated[use], n)])
        weight = 1. / (1 + (error / (.35 * limit))**2)
        update, _, rank, _ = np.linalg.lstsq(jac * weight[:, None], -error * weight, rcond=None)
        if rank != 6:
            raise ValueError('Degenerate alignment')
        rotation = Rotation.from_rotvec(update[3:]) * rotation
        origin += update[:3]
        if limit == .13 and np.linalg.norm(update) < 1e-6:
            break
    return rotation, origin, len(weight), np.linalg.cond(jac)


def derive(bag, trace):
    poses = load_trace(trace)
    with sqlite3.connect(Path(bag).resolve().as_uri() + '?mode=ro', uri=True) as db:
        start, end = [clouds(db, poses, last) for last in (False, True)]
    step = np.pi / 12
    raw = Rotation.from_quat(poses[-1, 4:8])
    yaw = np.round(raw.as_euler('zyx')[0] / step) * step
    for fold in (0, 1):
        fit, test = [[np.concatenate(x[index::2]) for x in (start, end)]
                     for index in (fold, 1-fold)]
        rotation, origin, count, cond = register(*fit, yaw)
        tree = cKDTree(voxel(test[0], .09))
        scan = voxel(test[1], .19)

        def score(rot, pos):
            return np.mean(tree.query(rot.apply(scan) + pos)[0] < .15)

        yield [fold, poses[-1, 0], len(start), len(end), np.degrees(yaw),
               *origin, *rotation.as_quat(), count, cond, len(scan),
               score(raw, poses[-1, 1:4]), score(Rotation.from_euler('z', yaw), np.zeros(3)),
               score(rotation, origin)]


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('baseline_gz')
    parser.add_argument('output_csv')
    args = parser.parse_args()
    rows = list(derive(args.bag, args.baseline_gz))
    with open(args.output_csv, 'w', newline='') as out:
        writer = csv.writer(out, lineterminator='\n')
        writer.writerow('fold stamp start_scans end_scans yaw_seed_deg x y z qx qy qz qw '
                        'fit_count condition held_points raw_hit seed_hit aligned_hit'.split())
        writer.writerows(rows)

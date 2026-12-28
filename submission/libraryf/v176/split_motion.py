"""Offline diagnostic only. Split relative raw dz into orientation and remaining motion terms."""
import argparse
import csv
import gzip
from pathlib import Path

import numpy as np


def rotate(q, v):
    """Apply ROS xyzw unit quaternions to row vectors."""
    xyz = q[:, :3]
    t = 2 * np.cross(xyz, v)
    return v + q[:, 3:4] * t + np.cross(xyz, t)


def split(clean, loss, end):
    """At one endpoint assume the same body-frame translation as the full-input run."""
    q = clean[1:, 4:8] if end else clean[:-1, 4:8]
    r = loss[1:, 4:8] if end else loss[:-1, 4:8]
    step = np.diff(clean[:, 1:4], axis=0)
    body = rotate(q * [-1., -1., -1., 1.], step)
    pose_term = rotate(r, body)[:, 2] - step[:, 2]
    # Leave any initial offset explicit. The first sample is not a displacement.
    return np.r_[0., np.cumsum(pose_term)]


def read(folder):
    rows = []
    with gzip.open(folder / "details.gz", "rt", errors="replace") as stream:
        for line in stream:
            _, marker, fields = line.partition("Odometry sample ")
            if marker:
                rows.append([float(x) for x in fields.split()[:8]])
    data = np.asarray(rows, dtype=float)
    if (len(data) < 2 or data.shape[1] != 8 or not np.isfinite(data).all() or
            not np.all(np.diff(data[:, 0]) > 0) or
            np.max(np.abs(np.linalg.norm(data[:, 4:8], axis=1) - 1.)) > 1e-6):
        raise ValueError("Missing or invalid sensor poses in " + str(folder))
    return data


def compare(ref, run, name):
    j = np.searchsorted(run[:, 0], ref[:, 0]).clip(1, len(run) - 1)
    j -= abs(run[j - 1, 0] - ref[:, 0]) < abs(run[j, 0] - ref[:, 0])
    i = np.flatnonzero(abs(run[j, 0] - ref[:, 0]) <= .0002)
    if len(i) < 2 or not np.all(np.diff(j[i]) > 0):
        raise ValueError("Insufficient or ambiguous time matches")
    a, b = ref[i], run[j[i]]
    z = b[:, 3] - a[:, 3]
    left, right = (split(a, b, end) for end in (False, True))
    dt = np.diff(a[:, 0])
    for label, k in (("peak", int(np.argmax(abs(z)))), ("last", len(z)-1)):
        if k == 0:
            raise ValueError("Largest error already present in initial pose")
        prediction = .5 * (left[k] + right[k])
        yield [name, label, k + 1, a[k, 0] - ref[0, 0], np.max(dt[:k]), np.sum(dt[:k] > .51),
               z[0], z[k], left[k], right[k], prediction, z[k] - z[0] - prediction]


def test():
    # Exactly one rigid change of basis plus an initial offset should give zero remainder.
    a = np.zeros((6, 8))
    a[:, 0] = np.arange(6)
    a[:, 1] = np.arange(6)
    a[:, 7] = 1.
    for axis in (5, 6):
        b = a.copy()
        b[:, axis] = np.sin(.1)
        b[:, 7] = np.cos(.1)
        b[:, 1:4] = rotate(b[:, 4:8], a[:, 1:4])
        b[:, 3] += 1.25
        for end in (False, True):
            predicted = split(a, b, end)
            np.testing.assert_allclose(predicted, b[:, 3] - 1.25, atol=1e-12)
    # An independent drift with zero rotation cannot be explained by attitude.
    b = a.copy()
    b[:, 3] = np.arange(6) * .1
    for r in compare(a, b, "translation"):
        np.testing.assert_allclose(r[-2:], [0., .5], atol=1e-12)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("single", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    test()
    ref = read(args.single / "offline-1")
    rows = []
    for case in ("imu2", "imu6", "lidar2", "lidar6", "drop2", "drop6"):
        rows.extend(compare(ref, read(args.single / (case + "-1")), case))
    with args.output.open("x", encoding="utf-8", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow("case target n time_s max_step_s over_510ms initial_z signed_z left_z right_z attitude_z remaining_z".split())
        writer.writerows(rows)

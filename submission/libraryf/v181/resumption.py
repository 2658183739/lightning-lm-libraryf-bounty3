"""Check actual gravity odometry after a state transition. No extrapolation or live input."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from panels import logs, validate_inputs


def compare(output, reference):
    # Independently bracket a clean trajectory in its own clock. No nearest
    # extrapolation across a recording boundary. Both outputs use the same anchor.
    t = output[:, 0]
    stamps = reference[:, 0]
    if len(reference) < 2 or np.any(np.diff(t) <= 0) or np.any(np.diff(stamps) <= 0):
        raise ValueError("Clock order or reference coverage")
    j = np.searchsorted(stamps, t).clip(1, len(stamps)-1)
    prev, nxt = stamps[j-1], stamps[j]
    nearest = np.where(abs(t-prev) < abs(t-nxt), prev, nxt)
    exact = abs(t-nearest) <= .005
    mask = (t >= stamps[0]) & (t <= stamps[-1]) & (exact | (nxt-prev <= .220))
    tt = np.where(exact, nearest, t)[mask]
    pos = np.stack([np.interp(tt, stamps, x) for x in reference[:, 1:4].T], axis=1)
    rotations = Slerp(stamps, Rotation.from_quat(reference[:, 4:8]))(tt)
    d = output[mask, 1:4] - pos
    angle = np.rad2deg((rotations.inv()*Rotation.from_quat(output[mask, 4:8])).magnitude())
    if not np.all(np.isfinite(d)) or not np.all(np.isfinite(angle)):
        raise ValueError("Nonfinite pose")
    return mask, d, angle


def record(side, case, clean):
    meta, _, y, _, lines = case
    hold, = [float(z.split()[2]) for z in lines if z.startswith("History hold ")]
    state, = [float(z.split()[3]) for z in lines if z.startswith("History resume after ")]
    poses = y[y[:, 0] >= hold-.005]
    if len(poses) < 5 or poses[0, 0]-hold < state-.001:
        raise ValueError("No confirmed sequence after the transition")
    valid, delta, angle = compare(poses, clean)
    dist = np.linalg.norm(delta, axis=1)
    # Do not silently replace missing early frames with later ones.
    first5 = int(valid[:5].sum())
    if not first5:
        raise ValueError("No reference for any of the first five")
    return dict(test=meta["test"], version=side, sequence=meta["sequence"],
                state_s=state, first_pose_s=poses[0, 0]-hold,
                confirm5_s=poses[4, 0]-hold, followup_s=poses[-1, 0]-poses[0, 0],
                observed=len(poses), matched=len(dist),
                first5_matched=first5, first_m=dist[0] if valid[0] else "",
                first5_max_m=max(dist[:first5]), worst_m=max(dist),
                max_z_m=max(abs(delta[:, 2])), first5_max_deg=max(angle[:first5]), worst_deg=max(angle),
                max_interval_s=max(np.diff(poses[:, 0])))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("previous", "candidate", "output"):
        cli.add_argument(key, type=Path)
    args = cli.parse_args()
    roots = (args.previous, args.candidate)
    a, b = (logs(p/"gate", "clean") for p in roots)
    validate_inputs(a, b)
    if not np.array_equal(a[2], b[2]):
        raise ValueError("Different clean references")
    records = []
    for path in sorted((args.candidate/"long").glob("loss*-*.json")):
        key = path.stem.rsplit("-", 1)[0]
        tests = [logs(p/"long", key) for p in roots]
        validate_inputs(*tests)
        for side, case in zip(("old", "new"), tests):
            row = record(side, case, a[2])
            records.append({k: round(float(v), 6) if isinstance(v, (float, np.floating)) else v
                            for k, v in row.items()})
    if len(records) != 20:
        raise ValueError("Incomplete panel")
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)

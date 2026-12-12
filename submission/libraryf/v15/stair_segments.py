"""Check local travel distances against four same-scan ICP trajectories.

No rigid alignment, endpoint fitting or choice of a preferred ICP direction.
Requires the ordered 165-scan M20 stair sequence used in the v14 audit.
"""
import argparse
import json
from pathlib import Path
import re

import numpy as np


def distances(xyz, lag):
    return np.linalg.norm(xyz[lag:] - xyz[:-lag], axis=1)


def evaluate(folder, icp):
    log, = (folder / "log").glob("lightning-*/details.*")
    rows = re.findall(r"(?:Odometry sample |trace14 )([^\n]+)", log.read_text(errors="replace"))
    odom = np.asarray([np.fromstring(row, sep=" ")[:4] for row in rows])
    if (odom.shape != (162, 4) or not np.isfinite(odom).all()
            or not np.all(np.diff(odom[:, 0]) > 0)):
        raise ValueError("Incomplete odometry")
    refs = json.loads(icp.read_text(encoding="utf-8"))
    if set(refs) != {f"{leaf}_{direction}" for leaf in ("0.075", "0.12")
                     for direction in ("forward", "reverse")}:
        raise ValueError("Need both ICP directions at both resolutions")
    data = {key: np.asarray(ref["trajectory"])[3:] for key, ref in refs.items()}
    for xyz in data.values():
        if (xyz.shape != odom.shape or not np.isfinite(xyz).all()
                or not np.all(np.diff(xyz[:, 0]) > 0)
                or not np.all((odom[:, 0] - xyz[:, 0] > .05) & (odom[:, 0] - xyz[:, 0] < .15))):
            raise ValueError("Unexpected ICP time coverage or scan alignment")
    result = {}
    for lag in (5, 10, 20):
        est = distances(odom[:, 1:], lag)
        block = {}
        for name, xyz in data.items():
            delta = np.abs(est - distances(xyz[:, 1:], lag))
            block[name] = dict(n=len(delta), median_m=float(np.median(delta)),
                               p95_m=float(np.quantile(delta, .95)), max_m=float(delta.max()))
        result[str(lag)] = block
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("folder", "icp", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(evaluate(args.folder, args.icp), indent=2,
                                     allow_nan=False) + "\n", encoding="utf-8")

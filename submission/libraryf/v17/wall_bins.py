"""Audit sensitivity to histogram origin without changing the main wall score."""
import argparse
import json
from pathlib import Path

import numpy as np

from evaluate_fixed_libraryf_regions import fit_line, WALLS, read_pcd_xyz


def audit(folder):
    cloud = read_pcd_xyz(folder / "map/global.pcd")
    report = {}
    for name, (axis, bounds, span) in WALLS.items():
        tangent = 1 - axis
        near = cloud[(cloud[:, axis] > bounds[0]) & (cloud[:, axis] < bounds[1])
                     & (cloud[:, tangent] > span[0]) & (cloud[:, tangent] < span[1])
                     & (cloud[:, 2] > 1.3)]
        rows = []
        for shift in (0., .1, .2, .3):
            # Leave the selection bounds, point support rule and 3 m strip width unchanged.
            origin = bounds[0] - shift
            hist, edges = np.histogram(near[:, axis], bins=np.arange(origin, bounds[1], .4))
            i = hist.argmax()
            center = float((edges[i] + edges[i + 1]) / 2)
            selected = near[np.abs(near[:, axis] - center) < 1.5]
            if len(selected) < 100 or np.ptp(np.quantile(selected[:, tangent], [.05, .95])) < 35:
                raise ValueError(f"Not enough points on {name} with offset {shift}")
            _, _, angle, rms = fit_line(selected[:, :2])
            rows.append(dict(origin_offset_m=-shift, center_m=center, points=len(selected),
                             angle_deg=angle, rms_m=rms))
        print(folder.name, name, [(round(r["center_m"], 2), round(r["rms_m"] * 100, 2)) for r in rows])
        report[name] = rows
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mapping16", type=Path)
    parser.add_argument("mapping17", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = {"ref16": audit(args.mapping16), "ref17": audit(args.mapping17)}
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")

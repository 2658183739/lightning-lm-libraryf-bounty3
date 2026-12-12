"""Check the three exports, spatial coverage and independently repeated localization."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from compare import with_corners
from evaluate_fixed_libraryf_regions import Trajectory
from evaluate_native_walls import measure
from pcd_io import read_pcd_xyz
from v16 import motion_check
from v16.motion_check import indices
from v17.tracking_windows import summarize
from v17.wall_bins import audit


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cloud(path):
    with path.open("rb") as f:
        n, = [int(line.split()[1]) for line in f.read(1024).split(b"DATA ", 1)[0].splitlines()
              if line.startswith(b"POINTS ")]
    xyz = read_pcd_xyz(path)
    if len(xyz) != n or n == 0:
        raise ValueError(f"Invalid or non-finite points in {path}")
    return xyz


def coverage(mapping):
    dense = mapping / "dense.pcd"
    native = mapping / "map/global.pcd"
    source, output = cloud(dense), cloud(native)
    uniform = mapping / "uniform.pcd"
    base = cloud(uniform)
    if len(base) >= len(source) or not np.array_equal(source[:len(base)], base):
        raise ValueError("The complete map must start with the entire unmodified uniform grid")
    # Match XYZ exactly, including multiplicity. Neither ordering nor the other
    # PCD fields are needed to check that no coordinates were added or moved.
    def keys(rows):
        return np.ascontiguousarray(rows).view("V24").ravel()

    unique, inv, counts = np.unique(keys(source), return_inverse=True, return_counts=True)
    lookup = np.searchsorted(unique, keys(output))
    if (lookup.max() >= len(unique) or not np.array_equal(unique[lookup], keys(output))
            or np.any(np.bincount(lookup, minlength=len(unique)) > counts)):
        raise ValueError("The localization map is not a subset of the complete map")
    present = np.zeros(len(unique), dtype=bool)
    present[lookup] = True
    keep = present[inv.ravel()]
    # Reconstruct the local height reference independently from the exported
    # graph anchors. Each unit cell uses the closest node to its XY center.
    graph = np.loadtxt(Path(motion_check.__file__).resolve().parents[1] / "v14/references/mapping.csv",
                       delimiter=",", usecols=0)
    tr = Trajectory(mapping)
    anchors = tr.xyz[indices(tr.time, graph)]
    cells = np.floor(source)
    occupied = np.unique(keys(cells))
    kept = np.unique(keys(np.floor(output)))
    if not np.array_equal(occupied, kept):
        raise ValueError("Lost occupied metre cells")
    if not np.array_equal(occupied, np.unique(keys(np.floor(base)))):
        raise ValueError("Extra returns expanded the occupied metre cells")
    # Mirror float32 voxel assignment in the exporter. A real observation
    # must occupy a fresh fine voxel, including against the uniform prefix.
    fine = np.floor(source.astype(np.float32) * 20.).astype(np.float64)
    additions = keys(fine[len(base):])
    if len(np.unique(additions)) != len(additions) or np.isin(additions, keys(fine[:len(base)])).any():
        raise ValueError("Repeated fine voxel in extra returns")
    nearest = cKDTree(anchors[:, :2]).query(cells[:, :2] + .5)[1]
    low = source[:, 2] < anchors[nearest, 2] + 2.5
    if not keep[low].all():
        raise ValueError("Missing near-ground points")
    if low[len(base):].any():
        raise ValueError("Unexpected near-ground addition")
    return dict(uniform_points=len(base), original_points_preserved=len(base),
                added_fine_voxels=len(additions), uniform_sha256=sha256(uniform),
                uniform_native=with_corners(measure(uniform, None)),
                dense_sha256=sha256(dense), native_sha256=sha256(native),
                dense_points=len(source), native_points=len(output),
                occupied_metre_cells=len(occupied), retained_metre_cells=len(kept),
                near_ground_points=int(low.sum()), retained_near_ground=int(keep[low].sum()),
                dense_native=with_corners(measure(dense, None)), bin_shifts=audit(mapping))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("mapping", "first", "second", "output"):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    report = coverage(args.mapping)
    if args.first.resolve() == args.second.resolve():
        raise ValueError("Provide two localization runs")
    hashes = []
    for run in (args.first, args.second):
        if int((run / "exit-code.txt").read_text()) != 0:
            raise ValueError(f"Localization failed in {run}")
        before = (run / "map-sha256-before.txt").read_bytes()
        if (before != (run / "map-sha256-after.txt").read_bytes()
                or before.split()[0].decode() != report["native_sha256"]):
            raise ValueError("Wrong or modified map")
        hashes.append(sha256(run / "trajectory.txt"))
    if hashes[0] != hashes[1]:
        raise ValueError("Repeated localization differs")
    detail = {}
    tracking = motion_check.evaluate(args.mapping, args.first, series=detail)
    report["tracking"] = summarize(detail["translation_m"])
    report["sample_times_sha256"] = tracking["sample_times_sha256"]
    report["trajectory_sha256"] = hashes
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")

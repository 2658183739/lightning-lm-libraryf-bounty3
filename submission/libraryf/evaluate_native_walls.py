#!/usr/bin/env python3
"""Measure wall angles directly in Lightning-LM's merged point cloud."""

import argparse
import json
from pathlib import Path

import numpy as np

from evaluate_fixed_libraryf_regions import Trajectory, WALLS, fit_line, read_pcd_xyz


def align_to_run(cloud, reference, run):
    start = max(reference.time[0], run.time[0])
    end = min(reference.time[-1], run.time[-1])
    if end <= start:
        raise ValueError("Reference and candidate trajectories do not overlap")
    stamps = np.linspace(start, end, 400)
    before = np.column_stack([np.interp(stamps, run.time, x) for x in run.xyz.T])
    after = np.column_stack([np.interp(stamps, reference.time, x) for x in reference.xyz.T])
    before_xy, after_xy = before[:, :2], after[:, :2]
    keep = np.ones(len(stamps), dtype=bool)
    for _ in range(5):
        center_before, center_after = before_xy[keep].mean(axis=0), after_xy[keep].mean(axis=0)
        left, _, right = np.linalg.svd((before_xy[keep] - center_before).T @ (after_xy[keep] - center_after))
        rotation = left @ np.diag([1.0, np.linalg.det(left @ right)]) @ right
        offset = center_after - center_before @ rotation
        errors = np.linalg.norm(before_xy @ rotation + offset - after_xy, axis=1)
        keep = errors <= np.quantile(errors, 0.75)
    cloud[:, :2] = cloud[:, :2] @ rotation + offset
    z_offset = float(np.median(after[:, 2] - before[:, 2]))
    cloud[:, 2] += z_offset
    return {
        "yaw_deg": float(np.degrees(np.arctan2(rotation[0, 1], rotation[0, 0]))),
        "xy_offset_m": offset.tolist(),
        "z_offset_m": z_offset,
        "trajectory_p90_xy_residual_m": float(np.quantile(errors, 0.9)),
    }


def measure(path, reference):
    cloud = read_pcd_xyz(path)
    alignment = None if reference is None else align_to_run(cloud, reference, Trajectory(path.parent.parent))
    anchors = {}
    walls = {}
    for name, (axis, normal_bounds, tangent_bounds) in WALLS.items():
        tangent = 1 - axis
        near = cloud[(cloud[:, axis] > normal_bounds[0]) & (cloud[:, axis] < normal_bounds[1])
                     & (cloud[:, tangent] > tangent_bounds[0]) & (cloud[:, tangent] < tangent_bounds[1])
                     & (cloud[:, 2] > 1.3)]
        hist, edges = np.histogram(near[:, axis], bins=np.arange(*normal_bounds, 0.4))
        mode = hist.argmax()
        narrow = near[np.abs(near[:, axis] - (edges[mode] + edges[mode + 1]) / 2) < 1.5]
        span = float(np.diff(np.quantile(narrow[:, tangent], [0.05, 0.95]))[0]) if len(narrow) else 0.0
        supported = len(narrow) >= 100 and span >= 35.0
        walls[name] = {"pcd_points": len(narrow), "tangent_p05_p95_span_m": span, "supported": supported}
        if supported:
            anchors[name] = fit_line(narrow[:, :2])
            walls[name].update(angle_deg=anchors[name][2], in_sample_rms_m=anchors[name][3])
    result = {"alignment": alignment, "walls": walls}
    if len(anchors) != len(WALLS):
        return result
    deviations = {}
    for first, second, expected in (
        ("north", "east", 90), ("east", "south", 90), ("south", "west", 90),
        ("west", "north", 90), ("north", "south", 0), ("east", "west", 0),
    ):
        angle = abs(walls[first]["angle_deg"] - walls[second]["angle_deg"])
        deviations[f"{first}-{second}"] = abs(min(angle, 180 - angle) - expected)
    corners = []
    for first, second in (("north", "east"), ("east", "south"), ("south", "west"), ("west", "north")):
        center_a, normal_a, *_ = anchors[first]
        center_b, normal_b, *_ = anchors[second]
        corners.append(np.linalg.solve([normal_a, normal_b], [normal_a @ center_a, normal_b @ center_b]))
    sides = np.linalg.norm(np.diff(np.vstack([corners, corners[0]]), axis=0), axis=1)
    return dict(result, angle_deviations_deg=deviations, max_angle_deviation_deg=max(deviations.values()),
                longest_over_shortest_side=float(sides.max() / sides.min()), side_lengths_m=sides.tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("exports", nargs="+", type=Path)
    parser.add_argument("--align-reference", type=Path)
    args = parser.parse_args()
    reference = Trajectory(args.align_reference) if args.align_reference else None
    report = {path.parent.parent.name: measure(path, reference) for path in args.exports}
    args.output.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Evaluate different LibraryF replays using fixed raw scan IDs and wall points."""

import argparse
import json
import re
import sqlite3
import struct
from functools import lru_cache
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import PointCloud2

from pcd_io import read_pcd_xyz


class Trajectory:
    def __init__(self, run):
        files = list((run / "log").glob("lightning-*/details.*"))
        if not files and (run/'details.gz').is_file():
            import gzip
            text = gzip.decompress((run/'details.gz').read_bytes()).decode(errors='replace')
        elif len(files) == 1:
            text = files[0].read_text(errors="replace")
        else:
            raise ValueError(f"Expected one detailed replay log in {run}, found {files}")
        matches = re.findall(r"LIO: create kf (\d+),[^\n]+time: (\d+(?:\.\d+)?)",
                             text)
        self.time = np.array([float(stamp) for _, stamp in matches])
        with (run / "map" / "places.bin").open("rb") as f:
            data = b"".join(iter(lambda: f.read(262144), b""))
        magic, version, endianness, count, _ = struct.unpack_from("<8sIIIQ", data)
        stride = 56 + 1200 * 4
        if (magic, version, endianness) != (b"LLMPLACE", 1, 0x01020304):
            raise ValueError(f"Unexpected place index header in {run}")
        if (len(data) != 28 + count * stride or len(matches) != count
                or [int(number) for number, _ in matches] != list(range(count))
                or np.any(np.diff(self.time) <= 0)):
            raise ValueError(f"Place index and keyframe times do not match in {run}")
        poses = np.ndarray((count, 7), dtype="<f8", buffer=data, offset=28, strides=(stride, 8))
        self.xyz = poses[:, :3]
        self.rotation = Slerp(self.time, Rotation.from_quat(poses[:, 3:]))

    def covers(self, time):
        return self.time[0] <= time <= self.time[-1]

    def world(self, time, points):
        translation = np.array([np.interp(time, self.time, col) for col in self.xyz.T])
        return self.rotation(time).apply(points) + translation


class Bag:
    def __init__(self, path):
        self.connection = sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
        (topic,) = self.connection.execute("SELECT id FROM topics WHERE name='/LIDAR/POINTS'").fetchone()
        headers = self.connection.execute(
            "SELECT id, substr(data,1,12) FROM messages WHERE topic_id=?", (topic,)
        )
        rows = []
        for row, data in headers:
            if data[:2] != b"\x00\x01":
                raise ValueError(f"Unexpected CDR header for row {row}")
            sec, nsec = struct.unpack_from("<iI", data, 4)
            rows.append((sec + nsec * 1e-9, row))
        self.time, self.ids = map(np.array, zip(*sorted(rows)))

    def nearest(self, time):
        after = np.searchsorted(self.time, time).clip(1, len(self.time) - 1)
        before = after - 1
        return np.where(self.time[after] - time < time - self.time[before], after, before)

    @lru_cache(maxsize=112)
    def points(self, index):
        (data,) = self.connection.execute(
            "SELECT data FROM messages WHERE id=?", (int(self.ids[index]),)
        ).fetchone()
        msg = deserialize_message(data, PointCloud2)
        fields = {field.name: field for field in msg.fields}
        xyz = [fields[name] for name in ("x", "y", "z")]
        if msg.is_bigendian or any(field.datatype != 7 or field.count != 1 for field in xyz):
            raise ValueError(f"Unsupported point encoding for row {self.ids[index]}")
        points = np.column_stack([
            np.ndarray((msg.height, msg.width), dtype="<f4", buffer=msg.data,
                       offset=field.offset, strides=(msg.row_step, msg.point_step)).ravel()
            for field in xyz
        ])
        finite = np.isfinite(points).all(axis=1)
        distance = np.linalg.norm(points, axis=1)
        return points[finite & (distance >= 1.0) & (distance <= 35.0)]


REGIONS = {
    "upper_curve": (-48, 145, -34, 16),
    "west_revisit": (-61, -19, -217, -105),
}

WALLS = {
    "north": (1, (-122, -113), (12, 83)),
    "south": (1, (-220, -207), (15, 80)),
    "west": (0, (-8, 7), (-195, -132)),
    "east": (0, (93, 111), (-195, -133)),
}


def pairs_for_region(reference, bag, bounds, start, end):
    x0, x1, y0, y1 = bounds
    x, y = reference.xyz[:, :2].T
    inside = (x0 <= x) & (x <= x1) & (y0 <= y) & (y <= y1)
    ids = np.flatnonzero(inside & (reference.time > start + 0.2) & (reference.time < end - 0.2))
    tree = cKDTree(reference.xyz[ids, :2])
    matches = []
    for ia, ib in tree.query_pairs(4.0):
        a, b = ids[ia], ids[ib]
        if reference.time[b] - reference.time[a] >= 55:
            distance = float(np.linalg.norm(reference.xyz[a, :2] - reference.xyz[b, :2]))
            matches.append((distance, a, b))
    selected = []
    for distance, a, b in sorted(matches):
        if any(np.linalg.norm(reference.xyz[a, :2] - reference.xyz[prev[1], :2]) < 7
               for prev in selected):
            continue
        selected.append((distance, a, b))
    return [(distance, *map(int, bag.nearest(reference.time[[a, b]]))) for distance, a, b in selected]


def flat_cells(points):
    coords = np.floor(points[:, :2] / 0.5).astype(np.int64)
    order = np.lexsort((points[:, 2], coords[:, 1], coords[:, 0]))
    coords, z = coords[order], points[order, 2]
    cuts = np.r_[0, 1 + np.flatnonzero(np.any(np.diff(coords, axis=0), axis=1)), len(coords)]
    begins, ends = cuts[:-1], cuts[1:]
    enough = (ends - begins) >= 3
    begins, ends = begins[enough], ends[enough]
    length = ends - begins - 1

    def percentile(q):
        index = q * length
        left = np.floor(index).astype(int)
        frac = index - left
        return z[begins + left] * (1 - frac) + z[begins + np.ceil(index).astype(int)] * frac

    keep = (percentile(0.9) - percentile(0.1)) <= 0.15
    cells = coords[begins[keep]]
    return dict(zip(map(tuple, cells), percentile(0.5)[keep]))


def height_report(trajectory, bag, pairs):
    details, retained = [], {}
    for distance, a, b in pairs:
        rows = (int(bag.ids[a]), int(bag.ids[b]))
        times = [float(bag.time[a]), float(bag.time[b])]
        covered = all(trajectory.covers(time) for time in times)
        zs = []
        if covered:
            clouds = [trajectory.world(bag.time[index], bag.points(index)) for index in (a, b)]
            cells_a, cells_b = map(flat_cells, clouds)
            zs = [abs(cells_a[cell] - cells_b[cell]) for cell in cells_a.keys() & cells_b.keys()]
        valid = len(zs) >= 20
        if valid:
            retained[rows] = zs
        details.append({
            "bag_row_ids": rows,
            "stamp_s": times,
            "reference_pose_xy_distance_m": distance,
            "trajectory_covers_both_scans": covered,
            "cells": len(zs),
            "p90_m": float(np.quantile(zs, 0.9)) if valid else None,
        })
    combined = [z for pair in retained.values() for z in pair]
    return {
        "pair_count": len(details),
        "pairs_with_20_cells": sum(pair["p90_m"] is not None for pair in details),
        "cells": sum(pair["cells"] for pair in details),
        "cells_used_for_p90": len(combined),
        "pooled_p90_m": float(np.quantile(combined, 0.9)) if combined else None,
        "pairs": details,
    }, retained


def common_pair_report(reference, candidate):
    common = reference.keys() & candidate.keys()
    report = {"pair_count": len(common)}
    for name, samples in (("reference", reference), ("candidate", candidate)):
        zs = [z for pair in common for z in samples[pair]]
        report[f"{name}_p90_m"] = float(np.quantile(zs, 0.9)) if zs else None
        report[f"{name}_cells"] = len(zs)
    return report


def fit_line(points):
    mean = points.mean(axis=0)
    _, _, vectors = np.linalg.svd(points - mean, full_matrices=False)
    normal = vectors[1]
    rms = float(np.sqrt(np.mean(np.square((points - mean) @ normal))))
    angle = float(np.degrees(np.arctan2(vectors[0, 1], vectors[0, 0])) % 180)
    return mean, normal, angle, rms


def line_anchors(cloud):
    anchors = {}
    for name, (axis, normal_bounds, tangent_bounds) in WALLS.items():
        near = cloud[(cloud[:, axis] > normal_bounds[0]) & (cloud[:, axis] < normal_bounds[1])
                     & (cloud[:, 1 - axis] > tangent_bounds[0])
                     & (cloud[:, 1 - axis] < tangent_bounds[1]) & (cloud[:, 2] > 1.3)]
        hist, edges = np.histogram(near[:, axis], bins=np.arange(*normal_bounds, 0.4))
        i = hist.argmax()
        narrow = near[np.abs(near[:, axis] - (edges[i] + edges[i + 1]) / 2) < 1.5]
        mean, normal, angle, rms = fit_line(narrow[:, :2])
        anchors[name] = (mean, normal, angle, rms, len(narrow))
    return anchors


def wall_report(reference, trajectories, bag, anchors, start, end):
    assignments = {name: [] for name in WALLS}
    wall_centers = np.array([anchor[0] for anchor in anchors.values()])
    for pos in range(0, len(reference.time), 3):
        time = reference.time[pos]
        near = reference.xyz[pos, :2]
        if (time < start + 0.2 or time > end - 0.2
                or np.linalg.norm(wall_centers - near, axis=1).min() > 57):
            continue
        index = int(bag.nearest(time))
        time = bag.time[index]
        local = bag.points(index)
        world = reference.world(time, local)
        for name, (axis, _, tangent) in WALLS.items():
            center, normal, _, _, _ = anchors[name]
            mask = ((np.abs((world[:, :2] - center) @ normal) < 0.75)
                    & (world[:, 1 - axis] > tangent[0]) & (world[:, 1 - axis] < tangent[1])
                    & (world[:, 2] > 1.3) & (world[:, 2] < 20))
            if mask.sum() >= 100:
                assignments[name].append((time, local[mask][::7]))
    reports = {}
    for name, trajectory in trajectories.items():
        walls = {}
        wall_lines = {}
        for side, scans in assignments.items():
            covered_scans = [(t, p) for t, p in scans if trajectory.covers(t)]
            if not covered_scans:
                break
            points = np.concatenate([trajectory.world(t, p)[:, :2] for t, p in covered_scans])
            center, normal, angle, rms = fit_line(points)
            wall_lines[side] = (normal, normal @ center)
            walls[side] = {"angle_deg": angle, "in_sample_rms_m": rms,
                           "fixed_raw_scans": len(scans), "raw_scans": len(covered_scans),
                           "raw_points": len(points)}
        if len(walls) < len(WALLS):
            reports[name] = {"walls": walls, "max_angle_deviation_deg": None,
                             "longest_over_shortest_side": None}
            continue
        deviations = {}
        for left, right, expected in [("north", "east", 90), ("east", "south", 90),
                                      ("south", "west", 90), ("west", "north", 90),
                                      ("north", "south", 0), ("east", "west", 0)]:
            angle = abs(walls[left]["angle_deg"] - walls[right]["angle_deg"])
            deviations[f"{left}-{right}"] = abs(min(angle, 180 - angle) - expected)
        corners = []
        edge_order = ("north", "east", "south", "west")
        for side, next_side in zip(edge_order, (*edge_order[1:], edge_order[0])):
            normal, offset = wall_lines[side]
            next_normal, next_offset = wall_lines[next_side]
            normals = np.stack((normal, next_normal))
            if abs(np.linalg.det(normals)) < 0.1:
                break
            corners.append(np.linalg.solve(normals, (offset, next_offset)))
        side_lengths = None
        side_length_ratio = None
        if len(corners) == 4:
            lengths = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
            side_lengths = dict(zip((*edge_order[1:], edge_order[0]), lengths.tolist()))
            if lengths.min() > 0:
                side_length_ratio = float(lengths.max() / lengths.min())
        reports[name] = {"walls": walls, "angle_deviation_deg": deviations,
                         "max_angle_deviation_deg": max(deviations.values()),
                         "side_lengths_m": side_lengths, "longest_over_shortest_side": side_length_ratio}
    return reports


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", required=True, type=Path)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("runs", type=Path, nargs="*")
    args = parser.parse_args()
    reference = Trajectory(args.reference)
    cloud = read_pcd_xyz(args.reference / "map" / "global.pcd")
    anchors = line_anchors(cloud)
    runs = {"reference": reference} | {run.name: Trajectory(run) for run in args.runs}
    start, end = reference.time[0], reference.time[-1]
    bag = Bag(args.bag)
    pairs = {name: pairs_for_region(reference, bag, region, start, end)
             for name, region in REGIONS.items()}
    report = {
        "region_bounds_xy_in_reference": REGIONS,
        "wall_selection_in_reference": WALLS,
        "wall_anchors": {name: {"xy": mean.tolist(), "angle_deg": angle,
                                 "rms_m": rms, "points": count}
                         for name, (mean, _, angle, rms, count) in anchors.items()},
        "fixed_scan_pairs": {name: [[int(bag.ids[a]), int(bag.ids[b])] for _, a, b in selected]
                             for name, selected in pairs.items()},
    }
    if not args.plan_only:
        report["wall_angle"] = wall_report(reference, runs, bag, anchors, start, end)
        heights = {
            name: {region: height_report(run, bag, selected) for region, selected in pairs.items()}
            for name, run in runs.items()
        }
        report["height_difference"] = {
            name: {region: metrics | {"shared_valid_pairs_vs_reference":
                                      common_pair_report(heights["reference"][region][1], valid)}
                   for region, (metrics, valid) in regions.items()}
            for name, regions in heights.items()
        }
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()

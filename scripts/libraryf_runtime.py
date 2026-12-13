"""Opt-in M20 settings and checks. This module does not depend on ROS."""
import json
import math
import os
from pathlib import Path
import struct
import tempfile

import yaml


COMMON = """ADAPTIVE_INPUT BOUNDED_IMU_GAP COMPACT_DETAIL DETAIL_TILT FACADE_TRACKS LATE_HISTORY
MOTION_DETAIL SHORT_OVERLAP SOURCE_HEADING TRACKING_SUPPORT TRACKING_TRUST UPRIGHT_WALL"""
MODES = {
    "slam": "ORDERED_LOOP_SEED LOCAL_NORMALS LOCAL_PLANES MEDIUM_PLANES PLANE_CONFIDENCE VERIFIED_REVISITS WALL_HEADING",
    "localize": "MONOTONIC_POSE STARTUP_NDT TRACKING_CONTINUITY TRACKING_POINTS TURN_SHOCK",
}


def validate_config(config):
    if (config["fasterlio"]["lidar_type"] != 3 or config["fasterlio"]["skip_lidar_num"] not in (0, 2)
            or config["common"]["sensor_qos"] != "best_effort"
            or config["loop_closing"]["optimize_on_every_keyframe"]
            or config["system"]["with_ui"] or not config["system"]["with_loop_closing"]
            or config["system"]["with_g2p5"] or config["loop_closing"]["with_height"]
            or config["lidar_loc"]["force_2d"]):
        raise ValueError("LibraryF requires the 3D M20 preset with best_effort, loop closing, "
                         "no per-keyframe optimization, headless mode and skip_lidar_num 0 or 2.")


def cloud_time(raw):
    # PointCloud2 starts with Header.stamp immediately after the CDR encapsulation.
    if len(raw) < 12 or raw[:2] not in (b"\x00\x01", b"\x00\x00"):
        return None
    sec, nsec = struct.unpack_from("<iI" if raw[1] else ">iI", raw, 4)
    return sec * 10**9 + nsec if nsec < 10**9 else None


def timing(stamps, publishers):
    issues, report = [], {}
    if publishers != [1, 1]:
        issues.append("expected a single publisher per input, check the ROS domain")
    for name, samples in stamps.items():
        values = [v for v in samples if v is not None]
        if len(values) != len(samples) or len(set(values)) < 2:
            issues.append(name + " has invalid or frozen timestamps")
            continue
        gaps = [(b - a) / 1e9 for a, b in zip(values, values[1:])]
        report[name] = dict(first_ns=min(values), last_ns=max(values),
                            regressions=sum(g < 0 for g in gaps),
                            max_backstep_s=max(0., -min(gaps)), max_gap_s=max(gaps))
    if len(report) == 2 and (max(s["first_ns"] for s in report.values()) >=
                             min(s["last_ns"] for s in report.values())):
        issues.append("LiDAR and IMU time intervals do not overlap, check clock synchronization")
    return dict(timing=report, issues=issues)


def check_pcd(path):
    # No PCL import or cloud allocation on a memory-constrained robot.
    with path.open("rb") as stream:
        header = {}
        while stream.tell() < 4096:
            line = stream.readline(4096).split()
            if not line:
                raise ValueError("Incomplete PCD header: " + str(path))
            header[line[0]] = line[1:]
            if line[0] == b"DATA":
                break
        if len(header.get(b"POINTS", [])) != 1 or int(header[b"POINTS"][0]) <= 0:
            raise ValueError("Empty map cloud: " + str(path))
        sizes, counts = header[b"SIZE"], header[b"COUNT"]
        fields = header[b"FIELDS"]
        if (fields != [b"x", b"y", b"z", b"intensity", b"timestamp"]
                or sizes != [b"4", b"4", b"4", b"4", b"8"]
                or counts != [b"1"] * 5 or header[b"TYPE"] != [b"F"] * 5
                or header[b"HEIGHT"] != [b"1"] or header[b"WIDTH"] != header[b"POINTS"]):
            raise ValueError("Invalid PCD field layout: " + str(path))
        size = int(header[b"POINTS"][0]) * sum(int(s) * int(n) for s, n in zip(sizes, counts))
        if header.get(b"DATA") == [b"binary_compressed"]:
            lengths = stream.read(8)
            if len(lengths) != 8 or struct.unpack("<II", lengths)[1] != size:
                raise ValueError("Invalid compressed PCD: " + str(path))
            size = struct.unpack("<II", lengths)[0]
        elif header.get(b"DATA") != [b"binary"]:
            raise ValueError("Expected a binary Lightning map: " + str(path))
        if size <= 0 or path.stat().st_size != stream.tell() + size:
            raise ValueError("Inconsistent PCD payload size: " + str(path))
        return int(header[b"POINTS"][0])


def check_map(path, global_init, resident=False):
    lines = (path / "index.txt").read_text().splitlines()
    split = lines.index("# functional points")
    ids, cells = set(), set()
    points = 0
    if split < 2 or len(lines[0].split()) != 3 or not all(math.isfinite(float(x)) for x in lines[0].split()):
        raise ValueError("Invalid map origin or no tiles.")
    for row in lines[1:split]:
        number, x, y, filename = row.split(maxsplit=3)
        cell = (int(x), int(y))
        if (int(number) < 0 or str(int(number)) != number or number in ids or cell in cells
                or Path(filename).name != number + ".pcd"):
            raise ValueError("Invalid or duplicate tile: " + row)
        ids.add(number)
        cells.add(cell)
        points += check_pcd(path / (number + ".pcd"))
    if resident:
        # Bound the working set and the Manhattan diameter of the tile box.
        xs, ys = zip(*cells)
        if len(ids) > 16 or points > 2_200_000 or max(xs) - min(xs) + max(ys) - min(ys) > 8:
            raise ValueError("Map exceeds --resident-map limits. Retry without this option.")
    for row in lines[split + 1:]:
        fields = row.split()
        if len(fields) != 8 or not all(math.isfinite(float(x)) for x in fields[1:]):
            raise ValueError("Invalid functional point: " + row)
    check_pcd(path / "global.pcd")
    if global_init:
        # Keep the fixed-width header in sync with GlobalLocalization::Init.
        # The C++ loader also verifies the cloud fingerprint and descriptor values.
        index = path / "places.bin"
        with index.open("rb") as stream:
            head = stream.read(28)
        if len(head) != 28:
            raise ValueError("Incomplete places.bin header")
        magic, version, endian, count, _ = struct.unpack("<8sIIIQ", head)
        if (magic != b"LLMPLACE" or version != 1 or endian != 0x01020304
                or not 1 <= count <= 20000 or index.stat().st_size != 28 + count * (56 + 1200 * 4)):
            raise ValueError("Incompatible or truncated places.bin")
    return len(ids)


def localization_config(config, path, global_init, resident=False):
    check_map(path, global_init, resident)
    if not resident:
        return config
    data = yaml.safe_load(config)
    validate_config(data)
    maps = data["maps"]
    if (data["lidar_loc"]["update_dynamic_cloud"] or maps["load_dyn_cloud"] or maps["with_dyn_area"]
            or maps["save_dyn_when_quit"] or maps["save_dyn_when_unload"]
            or (maps["load_map_size"], maps["unload_map_size"]) != (2, 4)):
        raise ValueError("--resident-map requires a static map and default load/unload radii.")
    maps.update(load_map_size=8, unload_map_size=9)
    return yaml.safe_dump(data, sort_keys=False)


def options(mode, run):
    flags = {"LF_EXPERIMENT_" + key: "1" for key in (COMMON + " " + MODES[mode]).split()}
    if mode == "slam":
        flags.update(LF_EXPERIMENT_RESERVE=str(run / "uniform.pcd"),
                     LF_EXPERIMENT_STRUCTURE=str(run / "dense.pcd"))
    else:
        # NDT explicitly requests four workers. Bound each OpenMP team and
        # yield between calls so the sensor callbacks can run on small CPUs.
        flags.update(OMP_THREAD_LIMIT="2", OMP_WAIT_POLICY="PASSIVE")
    return dict(flags, MALLOC_ARENA_MAX="2", MALLOC_TRIM_THRESHOLD_="131072",
                OMP_NUM_THREADS="2", OPENBLAS_NUM_THREADS="1")


def prepare(root, profile, observed, args):
    config = Path(profile["config"]).read_text()
    validate_config(yaml.safe_load(config))
    if args.command == "localize":
        config = localization_config(config, args.map.expanduser().resolve(), args.global_init,
                                     getattr(args, "resident_map", False))
        if args.trajectory is not None and args.trajectory.expanduser().exists():
            raise ValueError("Use a fresh trajectory path for every run.")
    data = root / "data"
    data.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix="lf-" + args.command + "-", dir=str(data)))
    if args.command == "localize" and args.trajectory is None:
        args.trajectory = run / "traj.tum"
    settings = options(args.command, run)
    (run / "runtime.yaml").write_text(config)
    (run / "launch.json").write_text(json.dumps(dict(profile=profile, sensors=observed, env=settings,
                                                    args=vars(args)), default=str, indent=2) + "\n")
    for name in list(os.environ):
        if name.startswith("LF_EXPERIMENT_"):
            del os.environ[name]
    os.environ.update(settings)
    print("LibraryF launch record:", run, flush=True)
    return run

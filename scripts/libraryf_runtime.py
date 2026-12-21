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
    "slam": "GAP_COAST PARALLEL_WALLS PACK_FRAMES ORDERED_LOOP_SEED LOCAL_NORMALS LOCAL_PLANES MEDIUM_PLANES PLANE_CONFIDENCE VERIFIED_REVISITS WALL_HEADING",
    "localize": "LOAD_BUDGET LOCALIZATION_COAST MONOTONIC_POSE STARTUP_NDT TRACKING_CONTINUITY TRACKING_POINTS TURN_SHOCK",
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


def live_window(arrivals, now):
    """Require a sustained, recent stream even when the two stamp ranges overlap."""
    issues, ages = [], {}
    for name, samples in arrivals.items():
        age = now - samples[-1] if samples else None
        ages[name] = age
        if (len(samples) < (3 if name == "lidar" else 20) or
                samples[-1] - samples[0] < .5 or age > .5):
            issues.append(name + " is missing, stale or too brief")
    return dict(age_s=ages, live_issues=issues)


def check_map(path, global_init, resident=False, stats=None):
    lines = (path / "index.txt").read_text().splitlines()
    split = lines.index("# functional points")
    ids, cells = set(), set()
    points = largest = 0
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
        size = check_pcd(path / (number + ".pcd"))
        points += size
        largest = max(size, largest)
    xs, ys = zip(*cells)
    span = max(xs) - min(xs) + max(ys) - min(ys)
    small = len(ids) <= 16 and points <= 2_200_000 and span <= 8
    if stats is not None:
        stats.update(tiles=len(ids), points=points, span=span, small=small, largest=largest)
    if resident and not small:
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


def memory_headroom(meminfo=Path("/proc/meminfo"), cgroup=Path("/sys/fs/cgroup")):
    """Conservative Linux estimate. Unknown capacity disables automatic residency."""
    try:
        line = next(v for v in meminfo.read_text().splitlines()
                    if v.startswith("MemAvailable:"))
        available = int(line.split()[1]) * 1024
        for limit, used in (("memory.max", "memory.current"),
                            ("memory/memory.limit_in_bytes", "memory/memory.usage_in_bytes")):
            path = cgroup / limit
            if path.is_file():
                ceiling = path.read_text().strip()
                if ceiling != "max":
                    available = min(available, int(ceiling) - int((cgroup / used).read_text()))
        return max(0, available)
    except (OSError, ValueError, IndexError, StopIteration):
        return 0


def select_map(config, path, global_init, policy="auto", available=None):
    if policy not in ("auto", "resident", "tiled", "legacy"):
        raise ValueError("Unknown map loading policy")
    stats = {}
    check_map(path, global_init, policy == "resident", stats)
    data = yaml.safe_load(config)
    validate_config(data)
    maps = data["maps"]
    static = not (data["lidar_loc"]["update_dynamic_cloud"] or maps["load_dyn_cloud"]
                  or maps["with_dyn_area"] or maps["save_dyn_when_quit"] or maps["save_dyn_when_unload"]
                  or (maps["load_map_size"], maps["unload_map_size"]) != (2, 4))
    free = memory_headroom() if available is None else available
    stats.update(requested=policy, available_bytes=free, static=static, selected="legacy")
    if not static or policy == "legacy":
        if policy == "resident":
            raise ValueError("--resident-map requires a static map and default load/unload radii.")
        return config, stats
    if policy == "resident" or (policy == "auto" and stats["small"] and free >= 2 * 1024**3):
        maps.update(load_map_size=8, unload_map_size=9)
        stats["selected"] = "resident"
        return yaml.safe_dump(data, sort_keys=False), stats
    stats["selected"] = "prefetch" if free >= 512 * 1024**2 and stats["largest"] <= 500000 else "lazy"
    return config, stats


def localization_config(config, path, global_init, resident=False):
    return select_map(config, path, global_init, "resident" if resident else "legacy")[0]


def options(mode, run, cpus=None, map_plan=None):
    flags = {"LF_EXPERIMENT_" + key: "1" for key in (COMMON + " " + MODES[mode]).split()}
    if mode == "slam":
        flags.update(LF_EXPERIMENT_RESERVE=str(run / "uniform.pcd"),
                     LF_EXPERIMENT_STRUCTURE=str(run / "dense.pcd"))
    else:
        # NDT explicitly requests four workers. Bound each OpenMP team and
        # yield between calls so the sensor callbacks can run on small CPUs.
        flags.update(OMP_THREAD_LIMIT="2", OMP_WAIT_POLICY="PASSIVE")
    if mode == "slam":
        flags.update(LF_EXPERIMENT_PREVIEW_BUDGET="1")
    if map_plan and map_plan["selected"] in ("prefetch", "lazy"):
        flags.update(LF_EXPERIMENT_TILE_LAZY="1")
        if map_plan["selected"] == "prefetch":
            flags.update(LF_EXPERIMENT_TILE_PREFETCH="1")
    workers = "2"
    if cpus:
        from onboard import cpu_list
        selected = set()
        for part in cpu_list(cpus).split(","):
            bounds = [int(n) for n in part.split("-")]
            selected.update(range(bounds[0], bounds[-1] + 1))
        if len(selected) == 1:
            workers = "1"
            flags.update(OMP_THREAD_LIMIT="1", OMP_WAIT_POLICY="PASSIVE")
    if (mode == "localize" and map_plan and map_plan["selected"] == "prefetch"
            and map_plan["available_bytes"] >= 3 * 1024**3 and workers == "2"
            and (cpus or len(os.sched_getaffinity(0)) >= 2)):
        flags["LF_EXPERIMENT_WARM_TARGET"] = "1"
    # Avoid VM churn when mapping or sharing one CPU with the IMU publisher.
    trim = "131072"
    if mode == "slam":
        flags["MALLOC_MMAP_THRESHOLD_"] = "2097152"
        trim = "4194304"
    elif workers == "1":
        # Reuse tile-sized blocks between NDT targets on the single-core path.
        flags["MALLOC_MMAP_THRESHOLD_"] = "4194304"
        trim = "8388608"
    return dict(flags, MALLOC_ARENA_MAX="2", MALLOC_TRIM_THRESHOLD_=trim,
                OMP_NUM_THREADS=workers, OPENBLAS_NUM_THREADS="1")


def prepare(root, profile, observed, args):
    config = Path(profile["config"]).read_text()
    validate_config(yaml.safe_load(config))
    map_plan = None
    if args.command == "localize":
        policy = "resident" if getattr(args, "resident_map", False) else getattr(args, "map_policy", "auto")
        config, map_plan = select_map(config, args.map.expanduser().resolve(), args.global_init, policy)
        print("LibraryF map policy:", map_plan["selected"], flush=True)
        if args.trajectory is not None and args.trajectory.expanduser().exists():
            raise ValueError("Use a fresh trajectory path for every run.")
    data = root / "data"
    data.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix="lf-" + args.command + "-", dir=str(data)))
    if args.command == "localize" and args.trajectory is None:
        args.trajectory = run / "traj.tum"
    settings = options(args.command, run, profile.get("app_cpus"), map_plan)
    (run / "runtime.yaml").write_text(config)
    (run / "launch.json").write_text(json.dumps(dict(profile=profile, sensors=observed, env=settings,
                                                    map_plan=map_plan, args=vars(args)), default=str, indent=2) + "\n")
    for name in list(os.environ):
        if name.startswith("LF_EXPERIMENT_"):
            del os.environ[name]
    os.environ.update(settings)
    print("LibraryF launch record:", run, flush=True)
    return run


def replay_config(config, policy):
    """Override only the subscriber paired with our local rosbag publisher."""
    if policy not in ("reliable", "best_effort"):
        raise ValueError("Unknown replay QoS")
    data = yaml.safe_load(config)
    if data["common"]["sensor_qos"] != "best_effort":
        raise ValueError("Expected the unmodified live sensor preset")
    data["common"]["sensor_qos"] = policy
    return yaml.safe_dump(data, sort_keys=False)

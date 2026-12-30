#!/usr/bin/env python3
"""Keep a last-known-good pointer for completed v1.81 offline exports on Linux.

Use one private registry per physical site. Leave run directories immutable.
This never copies a map, restarts a node, or changes a live localization frame.
"""
import argparse
import fcntl
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "v181"))
from inspect_height import inspect, route_guard

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "v174"))
from review_route import inspect as inspect_route


def require(value, message):
    if not value:
        raise ValueError(message)


def digest(path):
    require(not path.is_symlink() and path.is_file() and path.stat().st_size, f"missing or unsafe {path}")
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def handoff_fraction(arc, chord, gravity, missing, duration):
    """Review joint use of the horizontal and vertical budgets after an outage.

    Do not credit a loop twice. Export permits some conflicts when a revisit
    supports the correction. Automatic eligibility for handoff is stricter.
    This is an engineering limit, not an estimate of the trajectory error.
    """
    require(all(math.isfinite(x) for x in (arc, chord, gravity, missing, duration))
            and min(arc, chord, missing, duration) >= 0, "invalid motion history")
    require(arc <= 5 + 10 * duration, "implausible motion")
    if missing <= max(3., .08 * duration):
        return None
    return math.hypot(chord / (2. + .01 * arc), gravity / max(3., 1. + .01 * arc))


def snapshot(run):
    run = Path(run).absolute()
    require(run == run.resolve(strict=True), "use a canonical run directory without symlinks")
    folder = run / "map"
    require(folder.is_dir() and not folder.is_symlink(), "unsafe map directory")
    files = ["run.json", "summary.json", "runtime.sha256", "details.gz", "output.sha", "mapped.sha"]
    hashes = {k: digest(run / k) for k in files}
    runtime = digest(HERE / "runtime.sha256")
    meta = json.loads((run / "run.json").read_text())
    report = json.loads((run / "summary.json").read_text())
    require(meta["case"] == "offline" and meta["exit"] == 0 and meta["loop_closing"] is True,
            "only successful offline reference runs with loop closing")
    require(meta["source"]["revision"] == "v1.81.0-rc2" and hashes["runtime.sha256"] == runtime
            and meta["source"]["commit"] == "runtime-sha256-" + runtime, "source mismatch")
    recording = meta["original_sha256"]
    require(re.fullmatch(r"[a-f0-9]{64}", recording), "missing recording provenance")
    counts = meta["input_counts"]
    require(len(counts) == 2 and all(type(n) is int and n > 0 for n in counts)
            and counts == report["input_counts"] == report["received"] == report["worker"]
            and report["evicted"] == [0, 0] and report["overflow_events"] == report["zero_matches"] == 0,
            "incomplete run or dropped data")
    require(re.fullmatch(r"[0-9a-f]{64}  \S.*liblightning\.libs\.so", (run / "mapped.sha").read_text().strip()),
            "no mapped library evidence")
    declared = run.parent / "lib.sha256"
    require(digest(declared) == hashes["mapped.sha"], "loaded library differs from suite manifest")
    log = run / "details.gz"
    require(inspect_route(log)["status"] == "NO_ALERT", "sensor or loop review required")
    checks = saves = 0
    with gzip.open(log, "rt", errors="replace") as lines:
        for line in lines:
            require("Map export blocked" not in line and "Quarantine " not in line, "quarantined")
            if "Integrity arc " in line:
                parts = line.split("Integrity arc ", 1)[1].split()
                require(len(parts) == 13 and parts[1::2] == ["chord", "gravity", "missing", "duration", "verified_dz", "tilt_delta"]
                        and all(math.isfinite(float(n)) for n in parts[::2]), "incomplete integrity check")
                arc, chord, gravity, missing, duration, verified, tilt = map(float, parts[::2])
                require(tilt >= 0, "invalid tilt change")
                risk = handoff_fraction(arc, chord, gravity, missing, duration)
                require(risk is None or tilt <= .075 or chord <= max(2., .0075 * arc),
                        "tilt and deformation after loss, keep previous map")
                if missing > max(3., .20 * duration):
                    lift = abs(verified)
                    require(chord <= max(3., .009 * arc) or lift <= max(3., .008 * arc),
                            "coupled deformation after loss, keep previous map")
                    unresolved = (tilt > .05 and chord > max(2., .005 * arc)
                                  and abs(gravity) > max(3., .0075 * arc)
                                  and lift > max(2., .005 * arc)
                                  and gravity * verified < 0. and lift < abs(gravity))
                    require(not unresolved, "unresolved tilt after loss, keep previous map")
                require(risk is None or risk <= 1., "combined deformation after loss, keep previous map")
                checks += 1
            if "map saved: " in line:
                require(checks == 1 and line.split("map saved: ", 1)[1].strip() == str(folder),
                        "wrong export path or order")
                saves += 1
    require(checks == saves == 1, "expected one verified export")
    for path in folder.iterdir():
        hashes["map/" + path.name] = digest(path)
    lines = (run / "output.sha").read_text().splitlines()
    require(len(lines) == 2 and set(lines) == {
        hashes["map/" + name] + "  " + str(folder / name) for name in ("places.bin", "global.pcd")
    }, "export checksum mismatch")
    rows = (folder / "index.txt").read_text().splitlines()
    require(rows and len(rows[0].split()) == 3 and all(math.isfinite(float(v)) for v in rows[0].split()),
            "invalid origin")
    tiles = set()
    for row in rows[1:]:
        if row.startswith("#"):
            break
        m = re.fullmatch(r"(\d+)\s+-?\d+\s+-?\d+\s+(\d+\.pcd)", row.strip())
        require(m and m[1] + ".pcd" == m[2] and m[2] not in tiles, "invalid tile index")
        tiles.add(m[2])
    require(tiles and tiles == {p.name for p in folder.glob("*.pcd") if p.name != "global.pcd"},
            "missing or unindexed tile")
    shape = inspect(run)
    if shape["height_advisory"]:
        print(f"WARNING {run}: {shape['height_advisory']}", file=sys.stderr)
    require(shape["continuity"] == "no_alert",
            "unobserved keyframe interval, review before handoff: " + str(shape))
    require(not shape["endpoint_alert"],
            f"endpoint height disagreement after loss delta={shape['drift_m']:.3f} m")
    require(shape["decision"] == "no_alert", f"interior height disagreement p95={shape['p95_m']:.3f} m")
    require(shape["frame_decision"] == "no_alert", "gravity frame audit requires review")
    require(shape["height_handoff"] == "no_alert",
            "runtime height warning requires review: " + shape["runtime_status"])
    return dict(run=str(run), recording=recording, hashes=hashes)


def verified(record):
    require(record and record == snapshot(record["run"]), "unavailable or altered map")
    return Path(record["run"]) / "map"


def publish(path, state):
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as f:
        name = Path(f.name)
        try:
            json.dump(state, f, sort_keys=True)
            f.flush()
            os.fsync(f.fileno())
            os.replace(name, path)
            d = os.open(path.parent, os.O_DIRECTORY)
            try:
                os.fsync(d)
            finally:
                os.close(d)
        finally:
            name.unlink(missing_ok=True)


def operate(root, command, run=None, *, extra_check=None):
    root = Path(root)
    root.mkdir(mode=0o700, exist_ok=True)
    path = root / "state.json"
    with (root / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        state = json.loads(path.read_text()) if path.exists() else dict(active=None, previous=None, rejected=[])
        active = state["active"]
        if command == "current":
            return verified(active)
        if command == "rollback":
            previous = state["previous"]
            dest = verified(previous)
            # The latest export may be unreadable. Never require it to be valid in order to undo it.
            state["rejected"].append(active["run"])
            state.update(active=previous, previous=None)
        elif command == "promote":
            record = snapshot(run)
            require(record["run"] not in state["rejected"], "rolled-back directory, use a fresh run")
            candidate = route_guard.load_route(Path(record["run"]))
            if active:
                original = verified(active)
                require(record["recording"] == active["recording"], "different reference recording")
                require(record["run"] != active["run"], "already active")
                # A write through a hard link would also corrupt the rollback copy.
                def inodes(folder):
                    return {(s.st_dev, s.st_ino) for s in (p.stat() for p in folder.iterdir())}
                require(inodes(original).isdisjoint(inodes(Path(record["run"]) / "map")),
                        "active and fallback maps must not share files")
                # Compare both to the pinned, reviewed reference and to the last release.
                # Comparing only consecutive maps would allow drift across promotions.
                origin = state.get("first_route")
                require(origin and route_guard.checksum(origin) == state.get("first_route_sha256"),
                        "missing or altered initial route")
                for reference in (origin, route_guard.load_route(Path(active["run"]))):
                    result = route_guard.compare(reference, candidate)
                    require(result["decision"] == "no_alert", "same recording route review: " + str(result))
                    # Optional stricter policies run under the same lock, before either pointer changes.
                    if extra_check is not None:
                        extra_check(reference, candidate)
            else:
                state.update(first_route=candidate, first_route_sha256=route_guard.checksum(candidate))
            state.update(active=record, previous=active)
            dest = Path(record["run"]) / "map"
        else:
            raise ValueError("unknown command")
        publish(path, state)
        return dest


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("registry", type=Path)
    commands = cli.add_subparsers(dest="command", required=True)
    for name in ("current", "rollback"):
        commands.add_parser(name)
    promotion = commands.add_parser("promote", help="only after visual and site review")
    promotion.add_argument("run", type=Path)
    args = cli.parse_args()
    try:
        print(operate(args.registry, args.command, getattr(args, "run", None)))
    except (ValueError, KeyError, TypeError, OSError, EOFError) as exc:
        sys.exit(f"Map handoff refused: {exc}")

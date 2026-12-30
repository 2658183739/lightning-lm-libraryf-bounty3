#!/usr/bin/env python3
"""Recompute vertical travel from the exported poses and the logged level stream."""
import argparse
import gzip
import json
import math
from pathlib import Path
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "v178"))
import route_guard


def rotate(q, v, inverse=False):
    """Rotate a vector by a unit quaternion (xyzw). Reject corrupt records."""
    length = math.hypot(*q)
    if len(q) != 4 or not abs(length - 1.) < 1e-5:
        raise ValueError("invalid attitude")
    x, y, z, w = (a / length for a in q)
    if inverse:
        w = -w
    a, b, c = v
    u, j, k = 2 * (y*c-z*b), 2 * (z*a-x*c), 2 * (x*b-y*a)
    return (a+w*u+y*k-z*j, b+w*j+z*u-x*k, c+w*k+x*j-y*u)


def logged(log, reports):
    epoch = 0
    transfer = None
    previous = -math.inf
    with gzip.open(log, "rt", errors="replace") as stream:
        for line in stream:
            if "Paired heights samples " in line:
                fields = line.split("Paired heights ", 1)[1].split()
                if fields[::2] != ("samples arc p95 drift native_peak gravity_peak gravity_drift "
                                   "gravity_p95 transfers enforced status").split() or len(fields) != 22:
                    raise ValueError("incomplete height report")
                reports.append(dict(zip(fields[::2], fields[1::2])))
            if "Level transfer " in line:
                stamp, number = line.split("Level transfer ", 1)[1].split()
                if transfer is not None or int(number) != epoch + 1:
                    raise ValueError("invalid transfer order")
                epoch += 1
                transfer = float(stamp)
            if "Gravity odometry " in line:
                row = list(map(float, line.split("Gravity odometry ", 1)[1].split()))
                if (len(row) != 12 or not all(map(math.isfinite, row))
                        or row[0] - previous <= 2 * route_guard.TOL
                        or (transfer is not None and not abs(row[0] - transfer) <= route_guard.TOL)):
                    raise ValueError("invalid gravity sample or transfer time")
                transfer, previous = None, row[0]
                yield row[0], row[3], rotate(row[4:8], (0., 0., 1.), inverse=True), epoch
    if transfer is not None:
        raise ValueError("unpaired transfer")


def poses(run, route):
    # load_route has already checked the header, file length and chronological ID order.
    with (run / "map/places.bin").open("rb") as f:
        for n, row in enumerate(route):
            f.seek(route_guard.HEADER.size + n * route_guard.STRIDE)
            raw = f.read(route_guard.POSE.size)
            if len(raw) != route_guard.POSE.size:
                raise ValueError("truncated pose")
            pose = route_guard.POSE.unpack(raw)
            if list(pose[:3]) != row[1:]:
                raise ValueError("pose changed during audit")
            yield pose[3:]


def project(route, rotations, levels):
    """Re-express map chords in the gravity basis of their end poses.

    Across an anchor change the between-segment displacement is unknown.
    Omit only that edge, while retaining all previously accumulated residuals.
    """
    route_guard.validate(route)
    ts, values = [], []
    prev = None
    native0 = native_peak = travel = level = arc = skipped = worst_dt = 0.
    transfers = 0
    it = iter(rotations)
    for stamp, h, body_up, epoch in levels:
        if len(ts) == len(route):
            continue
        row = route[len(ts)]
        if stamp < row[0] - route_guard.TOL:
            continue
        if not abs(stamp - row[0]) <= route_guard.TOL:
            raise ValueError("missing gravity sample")
        q = next(it, None)
        if q is None or not math.isfinite(h) or not abs(math.hypot(*body_up) - 1.) < 1e-5:
            raise ValueError("missing or invalid rotation/level")
        up = rotate(q, body_up)
        worst_dt = max(worst_dt, abs(stamp - row[0]))
        if prev is None:
            native0 = row[3] - h
        else:
            p, last_h, last_epoch = prev
            if epoch < last_epoch:
                raise ValueError("reversed segment")
            if epoch != last_epoch:
                transfers += 1
                skipped += math.dist(row[1:], p)
            else:
                delta = [x-y for x, y in zip(row[1:], p)]
                arc += math.hypot(*delta)
                travel += math.fsum(x*y for x, y in zip(delta, up))
                level += h - last_h
        native_peak = max(native_peak, abs(row[3] - h - native0))
        ts.append(row[0])
        values.append(travel - level)
        prev = row[1:], h, epoch
    if (len(values) != len(route) or len(values) < 12 or next(it, None) is not None
            or not all(map(math.isfinite, [*values, native_peak, arc, skipped]))):
        raise ValueError("incomplete or non-finite projection")
    drift = values[-1]
    errors = [abs(v - drift * ((t-ts[0]) / (ts[-1]-ts[0]))) for t, v in zip(ts, values)]
    p95 = sorted(errors)[math.ceil(.95 * len(errors))-1]
    review = (p95 > max(2., .005 * arc) or abs(drift) > max(3., .0075 * arc)
              or transfers >= len(values) - 1 or arc > 5. + 10. * (ts[-1] - ts[0]))
    return dict(native_peak_m=native_peak, gravity_peak_m=max(map(abs, values)),
                gravity_drift_m=drift, gravity_p95_m=p95, gravity_arc_m=arc,
                vertical_map_m=travel, vertical_level_m=level, max_dt_s=worst_dt,
                transfers=transfers, excluded_chords_m=skipped,
                frame_decision="review" if review else "no_alert")


def inspect(run):
    route = route_guard.load_route(run)
    log = run / "details.gz"
    native = route_guard.check_record(route, log)
    reports = []
    frame = project(route, poses(run, route), logged(log, reports))
    if len(reports) != 1:
        raise ValueError("expected one paired-height report")
    report = reports[0]
    if (int(report["samples"]) != len(route) or int(report["transfers"]) != frame["transfers"]
            or report["enforced"] not in ("0", "1")):
        raise ValueError("inconsistent report coverage")
    # The logger prints six significant figures. Runtime stores body-up as float32.
    for key in ("arc", "drift", "p95", "gravity_peak", "gravity_drift", "gravity_p95", "native_peak"):
        actual = (native if key in ("arc", "drift", "p95") else frame)[key + "_m"]
        if not math.isclose(float(report[key]), actual, rel_tol=1e-5, abs_tol=.0002):
            raise ValueError("log and map disagree on " + key)
    if report["enforced"] == "1" and report["status"] != "consistent":
        raise ValueError("enforced height check failed")
    coverage = route_guard.coverage(route, log)
    clear = (report["status"] == "consistent" and native["decision"] == "no_alert"
             and abs(native["drift_m"]) <= native["endpoint_limit_m"]
             and not native["endpoint_alert"] and frame["frame_decision"] == "no_alert"
             and coverage["continuity"] == "no_alert")
    return {**native, **frame, **coverage, "height_handoff": "no_alert" if clear else "review",
            "height_advisory": route_guard.height_advisory(native), "runtime_status": report["status"]}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run", type=Path)
    try:
        result = inspect(cli.parse_args().run)
    except (ValueError, OSError, EOFError, zlib.error, OverflowError) as exc:
        result = dict(decision="review", reason=str(exc))
    print(json.dumps(result, allow_nan=False, sort_keys=True))
    sys.exit(0 if result.get("height_handoff") == "no_alert" else 2)

"""Check repeated offline reconstructions of one immutable recording. No pose fitting."""
from bisect import bisect_left
import gzip
import hashlib
import json
import math
import re
import struct

HEADER = struct.Struct("<8sIIIQ")
POSE = struct.Struct("<7d")
STRIDE = POSE.size + 20 * 60 * 4  # GlobalLocalization::SaveIndex, v1
TOL = .0002
LIMIT_M = 2.


def validate(rows):
    if not 1 <= len(rows) <= 20000 or any(
            len(p) != 4 or not all(type(v) in (int, float) and math.isfinite(v) for v in p)
            for p in rows) or any(b[0] - a[0] <= 2 * TOL for a, b in zip(rows, rows[1:])):
        raise ValueError("invalid or ambiguous keyframe trajectory")


def coverage(rows, log):
    """Handoff only. A missing stretch cannot be checked by matching the surviving stamps."""
    validate(rows)
    gap = max((b[0] - a[0] for a, b in zip(rows, rows[1:])), default=0.)
    # A robot at rest can legitimately go many seconds without a new keyframe.
    # Use the sensor break observed by the front end, independent of the exported poses.
    stamps = [p[0] for p in rows]
    outage = crossing = 0.
    breaks = []
    with gzip.open(log, "rt", errors="replace") as stream:
        for line in stream:
            if "History hold " not in line:
                continue
            fields = line.split("History hold ", 1)[1].split()
            if len(fields) < 3 or fields[1] != "gap":
                raise ValueError("invalid history hold")
            end, span = float(fields[0]), float(fields[2])
            if not math.isfinite(end) or not math.isfinite(span) or span < 0.:
                raise ValueError("invalid history hold span")
            outage = max(outage, span)
            begin = end - span
            if span > 5. and begin <= stamps[-1] + TOL and end >= stamps[0] - TOL:
                breaks.append((begin, end, span))
            j = bisect_left(stamps, end - TOL)
            if span > 20. and 0 < j < len(stamps) and stamps[j-1] <= end - span + TOL:
                crossing = max(crossing, stamps[j] - stamps[j-1])
    # A short, unfinished run can look consistent before the next revisit.
    # Count only the time spanned by keyframes in this recovery epoch.
    # A later recovery must not supply evidence for the preceding one.
    breaks.sort()
    ratios = []
    for i, (_, end, span) in enumerate(breaks):
        j = bisect_left(stamps, end - TOL)
        stop = (bisect_left(stamps, breaks[i+1][0] + TOL)
                if i + 1 < len(breaks) else len(stamps))
        observed = stamps[stop-1] - stamps[j] if stop > j + 1 else 0.
        ratios.append(observed / span)
    ratio = min(ratios, default=None)
    review = crossing > 20. or (ratio is not None and ratio < 3.)
    return dict(max_keyframe_gap_s=gap, max_sensor_break_s=outage,
                crossing_s=crossing, min_followup_ratio=ratio,
                continuity="review" if review else "no_alert")


def load_route(run):
    """The place index has no stamps. Associate IDs only in strictly recorded order."""
    stamps = []
    with gzip.open(run / "details.gz", "rt", errors="replace") as f:
        for line in f:
            if "create kf " not in line or "export time:" not in line:
                continue
            m = re.search(r"create kf (\d+), export time: ([\d.]+)\s*$", line)
            if not m or int(m[1]) != len(stamps) or len(stamps) >= 20000:
                raise ValueError("invalid export order")
            stamps.append(float(m[2]))
    path = run / "map/places.bin"
    with path.open("rb") as f:
        head = f.read(HEADER.size)
        if len(head) != HEADER.size:
            raise ValueError("incomplete place index")
        magic, version, endian, n, _ = HEADER.unpack(head)
        if (magic != b"LLMPLACE" or version != 1 or endian != 0x01020304 or n != len(stamps)
                or path.stat().st_size != HEADER.size + STRIDE * n):
            raise ValueError("place index does not match the export log")
        rows = []
        for i, stamp in enumerate(stamps):
            f.seek(HEADER.size + i * STRIDE)
            raw = f.read(POSE.size)
            if len(raw) != POSE.size:
                raise ValueError("incomplete place pose")
            p = POSE.unpack(raw)
            if not abs(math.hypot(*p[3:]) - 1.) <= .001:
                raise ValueError("invalid place rotation")
            rows.append([stamp, *p[:3]])
    validate(rows)
    return rows


def gravity(log, history=None):
    """Stream only the timestamp and level-frame height from the same run."""
    with gzip.open(log, "rt", errors="replace") as stream:
        for line in stream:
            if history is not None and "Integrity arc " in line:
                fields = line.split("Integrity arc ", 1)[1].split()
                if len(fields) != 13 or fields[5:9:2] != ["missing", "duration"]:
                    raise ValueError("incomplete height history")
                history.append((float(fields[6]), float(fields[8])))
            if "Gravity odometry " in line:
                fields = line.split("Gravity odometry ", 1)[1].split()
                if len(fields) < 8:
                    raise ValueError("incomplete gravity odometry")
                yield float(fields[0]), float(fields[3])


def check_height(route, levels):
    """Compare two stages of ONE reconstruction, including for a first map.

    Remove endpoint offset and linear drift in the *difference* only. A real
    staircase present in both traces must survive. Do not correct either pose.
    """
    validate(route)
    start, end = route[0][0], route[-1][0]
    if len(route) < 12 or any(b[0] - a[0] > (end - start) / 8
                              for a, b in zip(route, route[1:])):
        raise ValueError("insufficient interior height coverage")
    delta = []
    last = -math.inf
    for stamp, z in levels:
        if not (math.isfinite(stamp) and math.isfinite(z) and stamp - last > 2 * TOL):
            raise ValueError("invalid or ambiguous gravity odometry")
        last = stamp
        if len(delta) == len(route):
            continue
        frame = route[len(delta)]
        if abs(stamp - frame[0]) <= TOL:
            delta.append(frame[3] - z)
        elif stamp > frame[0]:
            raise ValueError("missing gravity sample for keyframe")
    if len(delta) != len(route):
        raise ValueError("incomplete gravity odometry")
    drift = delta[-1] - delta[0]
    errors = [abs((d - delta[0]) - drift * ((row[0] - start) / (end - start)))
              for d, row in zip(delta, route)]
    if not all(math.isfinite(e) for e in errors):
        raise ValueError("invalid interior height residual")
    peak = max(errors)
    p95 = sorted(errors)[math.ceil(.95 * len(errors)) - 1]
    # The export and level frames can have a small residual tilt. Use the
    # same half-percent path allowance as the horizontal deformation check.
    arc = math.fsum(math.dist(a[1:], b[1:]) for a, b in zip(route, route[1:]))
    if not math.isfinite(arc) or arc > 5. + 10. * (end - start):
        raise ValueError("invalid interior path length")
    limit = max(LIMIT_M, .005 * arc)
    return dict(matches=len(delta), p95_m=p95, peak_m=peak, peak_s=route[errors.index(peak)][0]-start,
                drift_m=drift, arc_m=arc, limit_m=limit, above_2m=p95 > LIMIT_M,
                decision="review" if p95 > limit else "no_alert")


def check_record(route, log):
    """A straight ramp in the discrepancy is invisible after detrending.

    For degraded sensor coverage, also apply the exporter's existing vertical
    budget to the change between *matched* endpoints, without loop credits.
    Retain both decisions so the effect of this extra screen is auditable.
    """
    history = []
    result = check_height(route, gravity(log, history))
    if len(history) != 1:
        raise ValueError("expected one height history")
    missing, duration = history[0]
    if not (math.isfinite(missing) and math.isfinite(duration) and missing >= 0 and duration > 0):
        raise ValueError("invalid height history")
    degraded = missing > max(3., .08 * duration)
    limit = max(3., .0075 * result["arc_m"])
    endpoint = degraded and abs(result["drift_m"]) > limit
    result.update(missing_s=missing, duration_s=duration, endpoint_limit_m=limit,
                  interior_decision=result["decision"], endpoint_alert=endpoint)
    if endpoint:
        result["decision"] = "review"
    return result


def height_advisory(shape):
    """Surface disagreement even on long, uninterrupted, loop-corrected routes.

    An accurate correction can disagree with drifting odometry. Without
    independent height data we cannot tell which of the two is better.
    """
    if shape["above_2m"] or abs(shape["drift_m"]) > shape["endpoint_limit_m"]:
        return ("check floor levels independently before use: "
                f"export vs gravity p95={shape['p95_m']:.3f} m, "
                f"endpoint change={shape['drift_m']:.3f} m")
    return None


def inspect_height(run):
    route = load_route(run)
    log = run / "details.gz"
    shape = check_record(route, log)
    return {**shape, **coverage(route, log), "height_advisory": height_advisory(shape)}


def checksum(rows):
    return hashlib.sha256(json.dumps(rows, allow_nan=False, separators=(",", ":")).encode()).hexdigest()


def compare(reference, candidate):
    """Native timestamps, one-to-one, no alignment, interpolation or time shift."""
    validate(reference)
    validate(candidate)
    start, end = reference[0][0], reference[-1][0]
    counts = [0] * 4
    worst = None
    i = j = 0
    while i < len(reference) and j < len(candidate):
        a, b = reference[i], candidate[j]
        dt = a[0] - b[0]
        if abs(dt) <= TOL:
            bucket = min(3, int(4 * (a[0] - start) / max(end - start, TOL)))
            counts[bucket] += 1
            distance = math.dist(a[1:], b[1:])
            if worst is None or distance > worst:
                worst = distance
            i += 1
            j += 1
        elif dt < 0.:
            i += 1
        else:
            j += 1
    if worst is not None and worst > LIMIT_M:
        decision = "disagreement"
    elif sum(counts) < 12 or not all(counts):
        decision = "insufficient"
    else:
        decision = "no_alert"
    return dict(matches=sum(counts), quarters=counts, maximum=worst, decision=decision)

"""Check repeated offline reconstructions of one immutable recording. No pose fitting."""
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

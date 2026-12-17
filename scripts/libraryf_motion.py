"""Sanity-check a saved map against its keyframe log. No ground truth needed."""
import argparse
import gzip
import json
import math
from pathlib import Path
import re
import struct
import sys

HEADER = struct.Struct("<8sIIIQ")
STRIDE = 7 * 8 + 1200 * 4
STAMP = re.compile(r"LIO: create kf (\d+),[^\n]+time: (\d+(?:\.\d+)?)")


def check(run, max_speed=8.0, max_gap=None):
    for value in (max_speed, max_gap):
        if value is not None and (not math.isfinite(value) or value <= 0):
            raise ValueError("Limits must be finite and positive")
    logs = list((run / "log").glob("lightning-*/details.*"))
    maps = [p for p in (run / "map/places.bin", run / "data/map/places.bin") if p.is_file()]
    if len(logs) != 1 or len(maps) != 1:
        raise ValueError("Expected exactly one detailed log and one map in the run directory")
    opener = gzip.open if logs[0].suffix == ".gz" else open
    with opener(logs[0], "rt", errors="replace") as f:
        stamps = [m.groups() for line in f if (m := STAMP.search(line))]
    with maps[0].open("rb") as f:
        magic, version, endian, n, _ = HEADER.unpack(f.read(HEADER.size))
        if (magic, version, endian) != (b"LLMPLACE", 1, 0x01020304):
            raise ValueError("Unsupported place index")
        if n < 2 or n != len(stamps) or maps[0].stat().st_size != HEADER.size + n * STRIDE:
            raise ValueError("Inconsistent index length or pose count")
        prev = None
        speeds, gaps, distances = [], [], []
        for k, (kf, stamp) in enumerate(stamps):
            t = float(stamp)
            f.seek(HEADER.size + k * STRIDE)
            xyz = struct.unpack("<3d", f.read(24))
            if int(kf) != k or not all(map(math.isfinite, (*xyz, t))):
                raise ValueError(f"Invalid pose or keyframe number at {k}")
            if prev is not None:
                dt = t - prev[0]
                if dt <= 0:
                    raise ValueError(f"Non-increasing timestamp at {k}")
                dist = math.dist(xyz, prev[1])
                if not math.isfinite(dist / dt):
                    raise ValueError("Non-finite speed")
                gaps.append(dt)
                distances.append(dist)
                speeds.append(dist / dt)
            else:
                first = xyz
            prev = (t, xyz)
    review = []
    if max(speeds) > max_speed:
        review.append("pose speed exceeds configured limit")
    if max_gap is not None and max(gaps) > max_gap:
        review.append("check expected motion over long keyframe gap (stationary stops are possible)")
    return dict(status="REVIEW" if review else "OK", poses=n, review=review,
                path_m=sum(distances), delta_m=[a-b for a,b in zip(xyz, first)],
                peak_mps=max(speeds), peak_ending_kf=speeds.index(max(speeds))+1,
                longest_gap_s=max(gaps), gap_ending_kf=gaps.index(max(gaps))+1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="offline run or online replay's slam/ directory")
    parser.add_argument("--max-speed", type=float, default=8.0, help="review threshold in m/s")
    parser.add_argument("--max-gap", type=float, help="only specify for a continuously moving route, in s")
    args = parser.parse_args()
    try:
        result = check(args.run, args.max_speed, args.max_gap)
        print(json.dumps(result, indent=2, allow_nan=False))
        sys.exit(2 if result["review"] else 0)
    except (ValueError, OSError, EOFError, struct.error) as e:
        sys.exit(f"Cannot assess trajectory: {e}")

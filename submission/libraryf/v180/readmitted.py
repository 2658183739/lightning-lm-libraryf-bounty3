"""Check every newly exported panel against control maps, in native coordinates."""
import argparse
import csv
import hashlib
import subprocess
from pathlib import Path

import numpy as np
from panels import logs, validate_inputs


def audit(cloud, run, replay, paired):
    with paired.open(encoding="utf-8") as f:
        changed = [r for r in csv.DictReader(f)
                   if r["old_exported"] == "0" and r["new_exported"] == "1"]
    assert changed and len({r["test"] for r in changed}) == len(changed)
    keys = ["offline-1", "lidar6-1", "drop6-1"]
    dirs = [run / "official/single" / key / "map" for key in keys]
    metadata = [dict(panel="single", sequence="", library="") for _ in keys]
    for r in changed:
        group, key = r["panel"], r["test"]
        orig = logs(run / group, key)
        duplicate = logs(replay / group, key)
        validate_inputs(orig, duplicate)
        assert orig[0]["exported"] and duplicate[0]["exported"]
        for field in ("mask", "sequence", "library"):
            col = "new_library" if field == "library" else field
            assert orig[0][field] == duplicate[0][field] == r[col], key
        assert all(np.array_equal(orig[i], duplicate[i]) for i in (1, 2, 3)), key
        keys.append(key)
        dirs.append(replay / "verification" / key)
        metadata.append(dict(panel=group, sequence=r["sequence"], library=r["new_library"]))
    data = subprocess.check_output([str(cloud), *map(str, dirs)], text=True).splitlines()
    assert len(data) == len(keys)
    for key, meta, folder, line in zip(keys, metadata, dirs, data):
        n, a, b, c, d = map(int, line.split())
        assert n > 0 and 0 < a <= b and 0 < c <= d
        yield dict(test=key, **meta, points=n, common25=a, union25=b,
                   iou25=round(a/b, 6), common50=c, union50=d, iou50=round(c/d, 6),
                   pcd_sha256=hashlib.sha256((folder / "global.pcd").read_bytes()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("cloud", "run", "replay", "paired", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError("Do not disable assertions")
    rows = list(audit(args.cloud, args.run, args.replay, args.paired))
    with args.output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    for row in rows:
        print(row["test"], row["iou25"], row["iou50"])

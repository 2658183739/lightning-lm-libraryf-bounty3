"""Decode the complete map and all indexed tiles. Fail on missing or filtered XYZ points."""
import argparse
import hashlib
import json
from pathlib import Path

from pcd_io import read_pcd_xyz


def inspect_map(run):
    folder = run / "map"
    lines = (folder / "index.txt").read_text(encoding="utf-8").splitlines()
    indexed = [line.split(maxsplit=3) for line in lines[1:lines.index("# functional points")] if line.strip()]
    tiles = {row[0] + ".pcd" for row in indexed}
    expected = tiles | {"global.pcd"}
    if (not indexed or len(tiles) != len(indexed)
            or any(len(row) != 4 or Path(row[3]).name != row[0] + ".pcd" for row in indexed)
            or {f.name for f in folder.glob("*.pcd")} != expected):
        raise ValueError(f"Invalid tile index for {run}")
    result = {}
    for name in sorted(expected):
        path = folder / name
        with path.open("rb") as stream:
            header = stream.read(1024).split(b"DATA ", 1)[0]
        declared, = [int(s.split()[1]) for s in header.splitlines() if s.startswith(b"POINTS ")]
        n = len(read_pcd_xyz(path))
        if n == 0 or n != declared:
            raise ValueError(f"Empty, truncated or non-finite cloud {path}")
        result[name] = dict(points=n, bytes=path.stat().st_size,
                            sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("runs", type=Path, nargs="+")
    args = p.parse_args()
    reports = {run.name: inspect_map(run) for run in args.runs}
    args.output.write_text(json.dumps(reports, indent=2) + "\n", encoding="utf-8")
    print("Decoded and checked", sum(map(len, reports.values())), "PCD files")

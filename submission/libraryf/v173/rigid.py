"""Offline cross-check of internal shape. No transformed maps are written."""
import csv
import hashlib
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from shape import load, interp

ROOT = Path(__file__).resolve().parent


def points(exe, path, sha):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
    if h.hexdigest() != sha:
        raise ValueError("Wrong map digest " + str(path))
    raw = subprocess.check_output([exe, "--points", path])
    xyz = np.frombuffer(raw, dtype=np.float32).reshape(-1, 3).astype(np.float64)
    if not len(xyz) or not np.isfinite(xyz).all():
        raise ValueError("Empty or invalid cloud")
    return xyz


def align(x, y):
    """Least squares rigid transform x -> y. Never fit scale or warp."""
    a, b = x.mean(axis=0), y.mean(axis=0)
    u, s, vt = np.linalg.svd((x-a).T @ (y-b))
    if s[1] < s[0] * 1.e-6:
        raise ValueError("Insufficient spatial spread")
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    rotation = u @ vt
    return rotation, b-a @ rotation


def run(exe, xyz, root, table):
    with table.open(encoding="utf-8") as f:
        hashes = {row["run"]: row["global_pcd"] for row in csv.DictReader(f)
                  if row["suite"] == "workstation"}
    def cloud(case):
        key = ("offline" if case == "clean" else case) + "-4"
        path = root / key / "map" / "global.pcd"
        if not path.is_file():
            path = root / (case+".pcd")
        return points(exe, path, hashes[key]), hashes[key]
    target, clean_hash = cloud("clean")
    tree = cKDTree(target)
    clean = load(xyz / "clean.xyz.csv.gz")
    for case in ("drop2", "drop6"):
        poses = load(xyz / (case+".xyz.csv.gz"))
        source, digest = cloud(case)
        pairs = [(t, interp(poses, t), interp(clean, t))
                 for t in range(math.ceil(clean[0][0]), math.floor(clean[-1][0])+1)]
        pairs = [(t, a, b) for t, a, b in pairs if a is not None and b is not None]
        train = np.array([(a, b) for t, a, b in pairs if t%2 == 0])
        test = np.array([(a, b) for t, a, b in pairs if t%2 == 1])
        if min(len(train), len(test)) < 20:
            raise ValueError("Not enough independent timestamps")
        r, t = align(train[:, 0], train[:, 1])
        err = np.linalg.norm(test[:, 0] @ r + t - test[:, 1], axis=1)
        moved = source @ r + t
        forward = tree.query(moved)[0]
        backward = cKDTree(moved).query(target)[0]
        def symmetric(f):
            return .5 * (f(forward) + f(backward))
        yield dict(case=case, fit_n=len(train), test_n=len(test),
                   pose_rmse_m=np.sqrt(np.mean(err**2)), pose_p95_m=np.quantile(err,.95),
                   ref_n=len(target), points_n=len(source),
                   mean_capped_1m=symmetric(lambda x: np.minimum(x,1.).mean()),
                   share25=symmetric(lambda x: np.mean(x <= .25)),
                   query25=np.mean(forward <= .25), reference25=np.mean(backward <= .25),
                   share50=symmetric(lambda x: np.mean(x <= .5)),
                   sha256=digest, clean_sha256=clean_hash)


if __name__ == "__main__":
    if len(sys.argv) != 5:
        raise SystemExit("rigid.py CLOUD_EXE XYZ_DIR WORKSTATION_DIR REPLAYS.csv")
    rows = list(run(*(Path(v).resolve() for v in sys.argv[1:])))
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    for row in rows:
        writer.writerow({k: round(v, 6) if isinstance(v, (np.floating,float)) else v
                         for k,v in row.items()})

"""Reconstruct shifted input selections from the read-only M20 db3 and kit."""
import argparse
from contextlib import closing
import csv
import hashlib
from pathlib import Path
import re
import sqlite3


def selections(rows, kit):
    index = {k: [] for k in (1, 2)}
    for i, k, _ in rows:
        index[k].append(i)
    selected = {}
    for level in ("2", "6"):
        with (kit / "masks" / f"{level}.txt").open() as f:
            mask = [tuple(map(int, line.split())) for line in f if line.strip()]
        pairs = set(mask)
        selected[level] = {k: [n for n, i in enumerate(ids) if (i, k) in pairs]
                           for k, ids in index.items()}
        if sum(map(len, selected[level].values())) != len(mask):
            raise ValueError(f"unknown or repeated mask entry in level {level}")

    def shift(name):
        match = re.fullmatch(r"(imu|lidar|drop)([26])_early([1-9][0-9]*)", name)
        if not match:
            raise ValueError(name)
        kind, level, offset = match.groups()
        out = []
        for k in {"imu": (2,), "lidar": (1,), "drop": (1, 2)}[kind]:
            steps = int(offset) * (10 if k == 1 else 200)
            for n in selected[level][k]:
                if n < steps:
                    raise ValueError(f"shift would wrap around in {name}")
                out.append((index[k][n - steps], k))
        return sorted(out)

    return shift


def check(bag, kit, evidence, tables):
    with closing(sqlite3.connect(bag.resolve(strict=True).as_uri() + "?immutable=1&mode=ro", uri=True)) as c:
        rows = c.execute("SELECT id,topic_id,timestamp FROM messages ORDER BY timestamp,id").fetchall()
    if len(rows) != 75039 or len({t for _, _, t in rows}) != len(rows):
        raise ValueError("unexpected M20 Pro recording or timestamps")
    shift = selections(rows, kit)
    stamps = [(i, f"{t} 0\n".encode(), f"{t} 1\n".encode()) for i, _, t in rows]
    seen = set()
    for table in tables:
        with (evidence / (table + ".csv")).open() as f:
            records = [r for r in csv.DictReader(f) if "_early" in r["test"]]
        for r in records:
            pairs = shift(r["test"])
            digest = hashlib.sha256("".join(f"{i} {k}\n" for i, k in pairs).encode()).hexdigest()
            omitted = {i for i, _ in pairs}
            stream = hashlib.sha256()
            for i, deleted, kept in stamps:
                stream.update(deleted if i in omitted else kept)
            if (digest != r["mask"] or stream.hexdigest() != r["sequence"] or
                    len(omitted) != int(r["omitted"]) or digest in seen):
                raise ValueError(f"mask, count, sequence or uniqueness check failed for {r['test']}")
            seen.add(digest)
        print(table, len(records), "input selections matched")
    return len(seen)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("kit", type=Path)
    args = p.parse_args()
    if check(args.bag, args.kit, Path(__file__).with_name("evidence"),
             ("paired", "challenge", "future", "blind")) != 118:
        raise SystemExit("expected 118 distinct shifted masks")

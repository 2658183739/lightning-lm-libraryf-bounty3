"""Compare native offline exports with matched diagnostic replays, including vetoes."""
import argparse
import csv
import gzip
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "v178"))
import route_guard

CASES = {"end": (6.8, (130, 157, 179, 180, 181)),
         "long": (24, (180, 330, 349)),
         "gap45-rc": (45, (90, 218, 337))}


def records(base, production):
    for panel, (seconds, offsets) in CASES.items():
        for offset in offsets:
            key = "loss" + str(offset)
            file, = (base / panel).glob(key + "-*.json")
            ref = json.loads(file.read_text())
            actual = production / f"gap{seconds}-{offset}.json"
            new = json.loads(actual.read_text())
            if (new["test"] != key or new["seconds"] != seconds or
                    any(ref[k] != new[k] for k in ("test", "sequence", "mask")) or
                    ref["exported"] != new["has_cloud"] or
                    new["blocked"] == new["has_cloud"] or not new["tmp_removed"]):
                raise ValueError((key, "input or decision mismatch"))
            track = []
            if ref["exported"]:
                with gzip.open(file.parent / (key + ".xyz.csv.gz"), "rt", newline="") as f:
                    reader = csv.reader(f)
                    if next(reader) != ["stamp", "x", "y", "z"]:
                        raise ValueError("unexpected route format")
                    track = [list(map(float, row)) for row in reader]
                route_guard.validate(track)
            expected = route_guard.checksum(track) if track else ""
            if len(track) != new["route_n"] or expected != new["route_hash"]:
                raise ValueError((key, "timestamp or XYZ mismatch", len(track), new["route_n"]))
            row = {k: new.get(k, "") for k in (
                "test", "seconds", "sequence", "mask", "bag", "config", "exe", "library",
                "hold", "wait", "first_output_s", "status", "post_n", "blocked", "save_veto",
                "files", "tmp_removed", "route_n", "route_hash", "split", "shift_m", "turn_rad", "accepted")}
            row.update(panel=panel, diagnostic_lib=ref["library"], diagnostic_hash=expected,
                       diagnostic_n=len(track), staged=json.dumps(new["staged"]), merges=json.dumps(new["merges"]))
            yield row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path, help="diagnostic archive with end, long and gap45-rc")
    p.add_argument("production", type=Path, help="JSON files from outage_replay.py")
    p.add_argument("output", type=Path)
    a = p.parse_args()
    rows = list(records(a.archive, a.production))
    with a.output.open("x", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(len(rows), "comparisons,", sum(r["route_n"] for r in rows), "matching keyframes")


if __name__ == "__main__":
    main()

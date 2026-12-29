"""Compare glog stage times relative to the final raw odometry update on Library F.
Use same-host wall times only as diagnostics. Subscriber latency uses a different clock.
"""
import argparse
import csv
import datetime
import gzip
import hashlib
import re
from pathlib import Path


def trace(root, label, revision, mode):
    take = "offline-4" if mode == "library" else "online-4"
    folder = root / mode / take
    stages = dict(wide="Wide coast ", fit="verified revisits: pairs=",
                  reproject="Bridge reproject ", keyframe="kf 0, pose:",
                  cloud="global map: ", saved="Saved 3900 ")
    marks = {}
    with gzip.open(folder / "details.gz", "rt", errors="replace") as stream:
        for line in stream:
            if not re.match(r"^[IWFE]\d{4} \d\d:", line):
                continue
            if "Odometry sample " in line:
                name = "last"
            else:
                name = next((k for k, marker in stages.items() if k not in marks and marker in line), None)
                if name is None:
                    continue
            marks[name] = datetime.datetime.strptime(line[6:21], "%H:%M:%S.%f")
    times = {k+"_s": round((marks[k] - marks["last"]).total_seconds() % 86400, 6) for k in stages}
    if max(times.values()) > 1000 or list(times.values()) != sorted(times.values()):
        raise ValueError("inconsistent clock or stage order")
    with (folder / "cpu.csv").open(newline="") as stream:
        samples = list(csv.DictReader(stream))
    lib = (root / mode / "lib.sha256").read_text().split()[0]
    return dict(group=label, version=revision, test=mode+"/"+take, library=lib,
                runtime=hashlib.sha256((folder/"runtime.sha256").read_bytes()).hexdigest(),
                cpu_total_s=samples[-1]["cpu_s"], hwm_mib=int(samples[-1]["peak_kib"])/1024, **times)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("previous", type=Path)
    cli.add_argument("candidate", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--repeat", type=Path, help="additional offline roots 178/library and 179/library")
    args = cli.parse_args()
    rows = [trace(root, "suite", v, mode)
            for v, root in (("178", args.previous), ("179", args.candidate))
            for mode in ("library", "library-live")]
    if args.repeat:
        rows.extend(trace(args.repeat/v, "repeat", v, "library") for v in ("178", "179"))
    with args.output.open("x", newline="", encoding="utf8") as stream:
        w = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

"""Check saved-map startup and read-only behavior. Run from a built source root."""
import csv
import hashlib
import math
import os
from pathlib import Path
import subprocess
import sys
import gzip
import shutil
import sqlite3
import time

sys.path.insert(0, str(Path.cwd() / "scripts"))
from libraryf_runtime import options
from qualification import M20


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for part in iter(lambda: f.read(1024 * 1024), b""):
            h.update(part)
    return h.hexdigest()


def snapshot(folder):
    assert (folder / "places.bin").stat().st_size > 0
    return {str(p.relative_to(folder)): digest(p) for p in sorted(folder.rglob("*")) if p.is_file()}


def main(bag, workstation, out):
    assert digest(bag) == M20
    with sqlite3.connect(bag.as_uri() + "?mode=ro", uri=True) as db:
        t0 = db.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0] / 1e9
    config = workstation / "offline-4" / "run.yaml"
    exe = Path("bin/run_loc_offline").resolve()
    out.mkdir()
    with (out / "localize.csv").open("x", newline="") as table:
        for run in ("offline-4", "drop2-4", "drop6-4"):
            folder = workstation / run / "map"
            dest = out / run
            dest.mkdir()
            traj, log = dest / "loc.tum", dest / "log.txt"
            before = snapshot(folder)
            env = {k: v for k, v in os.environ.items() if not k.startswith("LF_EXPERIMENT_")}
            env.update(options("localize", dest, "8-11"))
            env.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="91", GLOG_logtostderr="1",
                       ROS_LOG_DIR=str(dest / "ros_log"))
            cmd = ["taskset", "-c", "8-11", str(exe), "--global_init", "--input_bag", str(bag),
                   "--config", str(config), "--map_path", str(folder), "--trajectory", str(traj), "--console=plain"]
            start = time.monotonic()
            with log.open("wb") as f:
                rc = subprocess.run(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, timeout=300).returncode
            seconds = round(time.monotonic() - start, 3)
            assert snapshot(folder) == before, "map was modified"
            times = []
            for line in traj.read_text().splitlines() if traj.exists() else []:
                row = list(map(float, line.split()))
                assert len(row) == 8 and all(math.isfinite(x) for x in row)
                times.append(row[0])
            gaps = [b - a for a, b in zip(times, times[1:])]
            entry = dict(run=run, exitcode=rc, valid=len(times), wall_s=seconds,
                         first_minus_first_db_s=round(times[0]-t0, 4) if times else "",
                         span_s=round(times[-1]-times[0], 4) if times else "",
                         max_gap_s=round(max(gaps), 4) if gaps else "",
                         nonincreasing=sum(x <= 0 for x in gaps), unchanged_files=len(before),
                         places_bin=before["places.bin"], config=digest(config), exe=digest(exe), dataset=M20)
            if run == "offline-4":
                writer = csv.DictWriter(table, fieldnames=list(entry), lineterminator="\n")
                writer.writeheader()
            writer.writerow(entry)
            table.flush()
            print(run, rc, len(times), seconds, entry["span_s"], flush=True)
            for p in (traj, log):
                if p.is_file():
                    with p.open("rb") as src, gzip.open(str(p) + ".gz", "wb", compresslevel=4) as dst:
                        shutil.copyfileobj(src, dst)
                    p.unlink()
            if rc not in (0, 2):
                raise RuntimeError("check run_loc_offline log")


if __name__ == "__main__":
    main(*(Path(arg).resolve() for arg in sys.argv[1:]))

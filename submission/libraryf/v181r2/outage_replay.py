"""Reproduce a two-sensor gap on the installed, unmodified offline program.
The temporary map and temporary input are discarded. Requires a staged replay kit.
"""
import argparse
import csv
import hashlib
import gzip
import json
import os
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "v178"))
import route_guard


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for b in iter(lambda: f.read(2**20), b""):
            h.update(b)
    return h.hexdigest()

def require(x, msg):
    if not x:
        raise RuntimeError(msg)

def mask_for(rows, seconds, end, evidence):
    """Verify the entire timestamp/keep sequence against the frozen diagnostic run."""
    stop = rows[0][2] + end * 10**9
    pairs = [(i, j) for i, j, t in rows if j in (1, 2) and stop-round(seconds*10**9) <= t < stop]
    mask = "".join(f"{i} {j}\n" for i, j in pairs)
    omitted = {i for i, _ in pairs}
    stream = hashlib.sha256()
    for i, _, t in rows:
        stream.update(f"{t} {int(i not in omitted)}\n".encode())
    table = "paired.csv" if seconds != 45 else "extended.csv"
    with (evidence/table).open(encoding="utf-8-sig") as f:
        r, = [row for row in csv.DictReader(f)
              if row["test"] == f"loss{end}" and
              (row.get("panel") == ("long" if seconds == 24 else "end") if seconds != 45 else row.get("version") == "new")]
    require(len(pairs) == len(omitted) > 0 and stream.hexdigest() == r["sequence"], "sequence mismatch")
    if seconds != 45:
        require(hashlib.sha256(mask.encode()).hexdigest() == r["mask"], "mask mismatch")
    return mask, stream.hexdigest(), r


def main():
    args = argparse.ArgumentParser(description=__doc__)
    for arg in ("bag", "kit", "source", "scratch", "result"):
        args.add_argument("--" + arg, type=Path, required=True)
    args.add_argument("--evidence", type=Path, default=Path(__file__).resolve().parent / "evidence",
                      help="paired and extended reference tables for this run")
    args.add_argument("--end", type=int, required=True, help="outage end, seconds from first message")
    args.add_argument("--seconds", type=float, choices=(6.8, 24, 45), default=24)
    a = args.parse_args()
    bag, kit, root, scratch = (p.resolve(strict=True) for p in (a.bag, a.kit, a.source, a.scratch))
    require(not a.result.exists(), "existing output")
    require(shutil.disk_usage(scratch).free > bag.stat().st_size + 400*2**20, "space for input and map")
    sys.path[:0] = [str(kit), str(root/"scripts")]
    import run as runner
    from libraryf_runtime import options
    require(Path(runner.__file__).resolve() == kit/"run.py" and digest(bag) == runner.BAG_SHA, "expected M20 input")
    exe = root/"install/lightning/lib/lightning/run_slam_offline"
    cfg = kit/"configs/v155.yaml"
    lines = subprocess.check_output(["ldd", str(exe)], text=True).splitlines()
    lib = Path(next(x.split()[2] for x in lines if "liblightning.libs.so =>" in x))
    require(lib.resolve() == (root/"install/lightning/lib/liblightning.libs.so").resolve(), "wrong runtime")
    db = sqlite3.connect(bag.as_uri()+"?mode=ro&immutable=1", uri=True)
    try:
        rows = db.execute("SELECT id,topic_id,timestamp FROM messages ORDER BY timestamp,id").fetchall()
    finally:
        db.close()
    mask, sequence, expected = mask_for(rows, a.seconds, a.end, a.evidence)
    with tempfile.TemporaryDirectory(dir=scratch, prefix="gap-") as d:
        work = Path(d)
        (work/"masks").mkdir()
        (work/"masks/6.txt").write_bytes(mask.encode())
        runner.HERE = work
        os.environ["M20_MASK_DIR"] = d
        dest = work/"map"
        env = dict(os.environ, RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_LOCALHOST_ONLY="1",
                   ROS_LOG_DIR=str(work/"roslog"), FASTRTPS_DEFAULT_PROFILES_FILE=str(kit/"loopback.xml"))
        env.update(options("slam", work, str(min(os.sched_getaffinity(0)))))
        require(env.get("LF_EXPERIMENT_GAP_COAST") == "1", "missing operating profile")
        with runner.input_bag(bag, "drop6", work) as (temp, counts):
            proc = subprocess.run([exe, "--config", cfg, "--console=plain", "--input_bag", temp, "--map_path", dest],
                                  cwd=work, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, errors="replace", timeout=600)
        logs = [proc.stdout]
        for f in (work/"log").glob("**/*"):
            if f.is_file() and not f.is_symlink() and f.stat().st_size < 64*2**20:
                logs.append(f.read_text(errors="replace"))
        log = max(logs, key=lambda s: s.count("Gravity odometry "))
        def events(label):
            return [x.split(label, 1)[1].split() for x in log.splitlines() if "] " + label in x]
        samples = events("Gravity odometry ")
        holds = events("History hold ")
        resumes = events("History resume after ")
        require(len(holds) == len(resumes) == 1 and samples, "missing or ambiguous hold")
        held = float(holds[0][0])
        wait = float(resumes[0][0])
        post = [list(map(float, r)) for r in samples if float(r[0]) >= held-.0002]
        require(post and post[0][0]-held >= wait-.001, "missing or premature trusted output")
        files = [f for f in work.rglob("*") if f.is_file() and (dest in f.parents or f.suffix in (".bin",".pcd"))]
        blocked = any("Map export blocked by" in t for t in logs)
        local = events("RecoveryCheck local ")
        merges = [list(map(int, r)) for r in events("RecoveryCheck merge ")]
        staged = [list(map(int, r)) for r in events("RecoveryLayer staged ")]
        require(len(merges) <= 1 and len(staged) <= 1, "ambiguous recovery")
        if staged and staged[0][1]:
            require(merges and merges[0][1] >= 2 and merges[0][2] == staged[0][1] >= 96
                    and staged[0][0] >= 3 and wait <= 45, "unconfirmed transfer")
            require(not blocked, "unexpected veto after staging nonempty recovery cells")
        reasons = {s.split("Map export blocked by ", 1)[1].split(".")[0].strip()
                   for t in logs for s in t.splitlines() if "Map export blocked by " in s}
        require(len(reasons) == int(blocked), "missing or ambiguous veto reason")
        result = dict(test="loss"+str(a.end), seconds=a.seconds, sequence=sequence,
                      bag=runner.BAG_SHA, config=digest(cfg), exe=digest(exe),
                      starts=sum(int(s[1]) == 0 for s in local), merges=merges, staged=staged,
                      library=digest(lib), mask=hashlib.sha256(mask.encode()).hexdigest(), counts=counts,
                      status=proc.returncode, hold=held, wait=wait, trusted=len(samples), post=post,
                      witness=len(events("History level witness ")), blocked=blocked, files=len(files),
                      has_cloud=(dest/"global.pcd").is_file(), tmp_removed=not temp.exists())
        result["post_n"] = len(result.pop("post"))
        result["first_output_s"] = post[0][0] - held
        result["route_hash"] = ""
        result["route_n"] = 0
        if blocked:
            result["save_veto"] = next(iter(reasons))
        elif result["has_cloud"]:
            exported = max(logs, key=lambda t: t.count("export time:"))
            with gzip.open(work/"details.gz", "wt", encoding="utf-8") as history:
                history.write(exported)
            track = route_guard.load_route(work)
            route_guard.validate(track)
            result.update(route_hash=route_guard.checksum(track), route_n=len(track))
        seams = events("RecoveryLayer export seam ")
        require(len(seams) <= 1, "duplicate seam decision")
        if seams:
            seam, = seams
            require(seam[1::2] == ["shift_m", "turn_rad", "accepted"], "unknown seam event")
            result.update(split=int(seam[0]), shift_m=float(seam[2]), turn_rad=float(seam[4]),
                          accepted=int(seam[6]))
    require(not work.exists(), "temporary files retained")
    with a.result.open("x", encoding="utf8") as out:
        json.dump(result, out, indent=1, allow_nan=False)
        out.write("\n")
    print(result["test"], result["library"][:12], proc.returncode, wait, len(post), len(files), blocked, flush=True)
    export_expected = expected.get("new_exported") == "1" if a.seconds != 45 else expected["exported"] == "True"
    if export_expected:
        require(proc.returncode == 0 and result["has_cloud"] and not blocked, "unexpected rejection")
    else:
        require(proc.returncode == 1 and not files and blocked, "missing quarantine")
    if a.seconds == 6.8:
        require(result.get("accepted") == 1 and 0 <= result["shift_m"] <= .25 and
                0 <= result["turn_rad"] <= .05 and result["route_n"] > 0, "unexpected short recovery")
    state = float(expected["new_wait" if a.seconds != 45 else "state_s"])
    earliest = float(expected["new_first_output" if a.seconds != 45 else "first_pose_s"])
    require(result["tmp_removed"] and abs(wait-state) < 1.e-4 and
            abs(post[0][0]-held-earliest) < .001, "state or pose differs from recorded candidate")

if __name__ == "__main__":
    main()

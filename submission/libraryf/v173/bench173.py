#!/usr/bin/env python3
"""Linux ABBA replay. Run from ONE configured source cwd after source scripts/setup.bash.

python3 -B bench173.py PANEL_A PANEL_B KIT FIELD.db3 NEW_OUT 7,9,11 196 --test test.py
CPU order is drop6,imu6,clean; a single CPU selects a separate serial control.
One independent test.py invocation per case keeps its profile (one OpenMP thread).
Only CSV files survive. elapsed covers taskset through child exit, excluding the
barrier, input preparation, Python log processing and the other two processes.
"""
import argparse
import csv
import gzip
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import runpy
import shutil
from statistics import mean
import subprocess as sp
import sys
import tempfile
import time

CASES = ("drop6", "imu6", "clean")
LIB = "liblightning.libs.so"
HERE = Path(__file__).resolve()


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(4 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def measure(cmd, kwargs, cpu, lib, barrier, delay):
    """Reap exactly this PID. Never call poll(), wait() or communicate() first."""
    env = kwargs["env"]
    require(cmd[1:3] == ["-c", str(cpu)] and Path(cmd[3]).name == "run_slam_offline", cmd)
    require([env.get(k) for k in ("OMP_NUM_THREADS", "OMP_THREAD_LIMIT", "OPENBLAS_NUM_THREADS",
                                 "OMP_WAIT_POLICY")] == ["1", "1", "1", "PASSIVE"], "wrong profile")
    if barrier:
        barrier.wait(timeout=300)
        time.sleep(delay)  # avoid simultaneous SQLite WAL setup, as in the previous panel
    start = time.monotonic_ns()
    with sp.Popen(cmd, **kwargs) as p:
        proc = Path("/proc") / str(p.pid)
        verified = False
        # Verify that taskset exec'd the expected ELF with the same PID, that it is
        # pinned, and that the expected library is actually mapped (follow symlinks).
        for _ in range(100):
            time.sleep(.05)
            try:
                if (proc / "exe").samefile(cmd[3]) and os.sched_getaffinity(p.pid) == {cpu}:
                    maps = (proc / "maps").read_text().splitlines()
                    if any(Path(line.split(None, 5)[5]).samefile(lib)
                           for line in maps if line.endswith("/" + LIB)):
                        verified = True
                        break
            except (FileNotFoundError, ProcessLookupError):
                break
        _, status, usage = os.wait4(p.pid, 0)
        end = time.monotonic_ns()
        p.returncode = os.waitstatus_to_exitcode(status)
    if barrier:
        barrier.wait(timeout=900)
    require(verified, f"could not verify exec, CPU affinity and loaded library for {p.pid}")
    require(usage.ru_maxrss > 0 and usage.ru_utime > 0, "invalid wait4 sample")
    return sp.CompletedProcess(cmd, p.returncode), dict(
        pid=p.pid, cpu_process_s=round(usage.ru_utime + usage.ru_stime, 6),
        peak_kib=usage.ru_maxrss, elapsed=round((end - start) / 1e9, 6),
        start_ns=start, end_ns=end)


def worker(script, panel, kit, bag, w, cpu, domain, case, barrier, delay):
    """The subprocess hook is local to this one-shot child, never the orchestrator."""
    try:
        w.mkdir()
        (w / "natural").symlink_to(panel / "natural", target_is_directory=True)
        (w / "relock.src").symlink_to(panel / "relock.cc")
        os.environ.update(LF_PANEL_DOMAIN=str(domain), TMPDIR=str(w))
        original = sp.run
        sample = {}

        def capture(cmd, *args, **kwargs):
            if not isinstance(cmd, (list, tuple)) or cmd[0] != "taskset":
                return original(cmd, *args, **kwargs)  # includes the panel's ldd check
            require(not args and not sample, "unexpected taskset call or retry")
            result, metrics = measure(cmd, kwargs, cpu, panel / "natural" / LIB, barrier, delay)
            sample.update(metrics)
            return result

        sp.run = capture
        sys.path.insert(0, str(script.parent))
        sys.argv = [str(script), str(w), str(kit), str(bag), str(w / "result"), str(cpu), case]
        runpy.run_path(str(script), run_name="__main__")
        require(sample, "no taskset measurement")
        (w / "usage.json").write_text(json.dumps(sample))
    except BaseException:
        if barrier:
            barrier.abort()
        raise


def read_result(w, case, cpu, domain, run, hashes):
    path = w / "result" / (case + "-0.json")
    r = json.loads(path.read_text())
    u = json.loads((w / "usage.json").read_text())
    require((r["test"], r["cpu"], r["limit_s"], r["exitcode"], r["exported"],
             r["omp_num"], r["omp_limit"]) == (case, str(cpu), 0, 0, True, "1", "1"), path)
    require(abs(u["cpu_process_s"] - r["cpu_process_s"]) < .00001, "wait4/rusage mismatch")
    require(all(r[k] == hashes[k] for k in ("library", "src", "config", "exe", "relock")), "input changed")
    with gzip.open(path.with_suffix(".gz"), "rb") as f:
        poses = [b" ".join(line.split()[2:10]) for line in f if line.startswith(b"Odometry sample ")]
    require(len(poses) == r["frames"] > 5 and all(len(row.split()) == 8 for row in poses), path)
    row = dict(run=run, test=case, cpu=cpu, domain=domain, scheduling="profile", **u)
    row.update(pose_sha256=hashlib.sha256(b"\n".join(poses)).hexdigest())
    row.update({k: r[k] for k in "omp_num omp_limit frames omitted mask sequence config exe library src relock".split()})
    return row


def write_csv(path, rows):
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def summarize(rows):
    for case in CASES:
        group = [r for r in rows if r["test"] == case]
        a, b, c, d = group
        for k in "cpu domain omitted mask sequence config exe".split():
            require(len({r[k] for r in group}) == 1, f"{case}: changed {k}")
        s = dict(test=case, cpu=a["cpu"], n_per_version=2,
                 frames_equal=int(len({r["frames"] for r in group}) == 1),
                 a_repeat=int(a["pose_sha256"] == d["pose_sha256"]),
                 b_repeat=int(b["pose_sha256"] == c["pose_sha256"]),
                 all_poses_equal=int(len({r["pose_sha256"] for r in group}) == 1))
        for k in ("cpu_process_s", "elapsed", "peak_kib"):
            x, y = mean([a[k], d[k]]), mean([b[k], c[k]])
            s["a_mean_" + k], s["b_mean_" + k] = round(x, 6), round(y, 6)
            s[k + "_pct"] = round(100 * (y / x - 1), 4)
        yield s


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k in ("a", "b", "kit", "bag", "out"):
        cli.add_argument(k, type=Path)
    cli.add_argument("cpus", help="drop6,imu6,clean CPU numbers, or one CPU for serial control")
    cli.add_argument("domain", type=int, help="first of three ROS domains")
    kit_dir = HERE.parent if (HERE.parent / "test.py").is_file() else HERE.parent / "review"
    cli.add_argument("--test", type=Path, default=kit_dir / "test.py")
    cli.add_argument("--assets", type=Path, help="directory with masks.json.gz and shape.py")
    args = cli.parse_args()
    require(sys.platform == "linux" and __debug__ and hasattr(os, "wait4"), "use Linux python3 -B")
    sys.dont_write_bytecode = True
    cpus = [int(i) for i in args.cpus.split(",")]
    require(len(cpus) in (1, 3) and len(cpus) == len(set(cpus)) and
            set(cpus) <= os.sched_getaffinity(0) and 0 <= args.domain <= 230, "invalid CPU/domain")
    parallel = len(cpus) == 3
    require(not any(k.startswith("LF_EXPERIMENT_") for k in os.environ), "unset LF_EXPERIMENT_* first")
    for k in list(os.environ):
        if k.startswith("LF_PANEL_") or k in ("LF_SUBSET", "LF_TEST_OFFSET", "LF_TO_END",
                                              "LF_MINI_PCD", "OMP_THREAD_LIMIT"):
            os.environ.pop(k)
    os.environ.update(OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_WAIT_POLICY="PASSIVE",
                      LF_PANEL_SCHEDULING="profile", LF_PANEL_RUSAGE="1", PYTHONDONTWRITEBYTECODE="1",
                      TMPDIR="/dev/shm")
    panels = dict(A=args.a.resolve(), B=args.b.resolve())
    test, kit, bag = args.test.resolve(), args.kit.resolve(), args.bag.resolve()
    assets = args.assets.resolve() if args.assets else test.parent
    if not args.assets and not (assets / "masks.json.gz").exists():
        assets = assets / "review"
    exe = Path.cwd() / "install/lightning/lib/lightning/run_slam_offline"
    require("LD_LIBRARY_PATH" in os.environ and exe.is_file(), "run source scripts/setup.bash in source cwd")
    require(not args.out.exists(), f"output exists: {args.out}")
    common = dict(cwd=str(Path.cwd()), runner=sha(HERE), test=sha(test), config=sha(kit / "configs/v155.yaml"),
                  masks=sha(assets / "masks.json.gz"), shape=sha(assets / "shape.py"), exe=sha(exe),
                  runtime=sha(Path("scripts/libraryf_runtime.py")), loopback=sha(kit / "loopback.xml"),
                  bag=sha(bag), cpus=args.cpus, domain=args.domain)
    versions = {name: dict(version=name, panel=str(p), library=sha(p / "natural" / LIB),
                           src=sha(p / "natural/laser_mapping.cc"),
                           relock=sha(p / "relock.cc"), **common)
                for name, p in panels.items()}
    require(versions["A"]["library"] != versions["B"]["library"], "identical binaries")
    args.out.mkdir(parents=True)
    write_csv(args.out / "inputs.csv", list(versions.values()))
    ctx = mp.get_context("fork")
    rows = []
    with tempfile.TemporaryDirectory(dir="/dev/shm", prefix="bench173-") as root:
        tmp = Path(root)
        script = tmp / "test.py"
        shutil.copyfile(test, script)
        for name in ("masks.json.gz", "shape.py"):
            (tmp / name).symlink_to(assets / name)
        for index, name in enumerate("ABBA"):
            run = f"{index + 1}-{name}"
            print(run, flush=True)
            order = list(CASES if index < 2 else reversed(CASES))
            gate = ctx.Barrier(3) if parallel else None
            batch = []
            jobs = []
            for slot, case in enumerate(order):
                i = CASES.index(case)
                cpu, domain = cpus[i % len(cpus)], args.domain + i
                w = tmp / (run + "-" + case)
                p = ctx.Process(target=worker, args=(script, panels[name], kit, bag, w, cpu, domain,
                                                     case, gate, .18 * slot))
                p.start()
                jobs.append((p, w, case, cpu, domain))
                if not parallel:
                    p.join()
                    require(p.exitcode == 0, f"{run}/{case} failed")
            for p, *_ in jobs:
                p.join()
            for p, w, case, cpu, domain in jobs:
                require(p.exitcode == 0, f"{run}/{case} failed")
                batch.append(read_result(w, case, cpu, domain, run, versions[name]))
            if parallel:
                require(max(r["start_ns"] for r in batch) < min(r["end_ns"] for r in batch),
                        "no three-way overlap")
                overlap = (min(r["end_ns"] for r in batch) - max(r["start_ns"] for r in batch)) / 1e9
                for r in batch:
                    r.update(overlap_s=round(overlap,6), fraction=round(overlap / r["elapsed"],6))
            rows.extend(batch)
            for _, w, *_ in jobs:
                shutil.rmtree(w)
    rows.sort(key=lambda r: (CASES.index(r["test"]), r["run"]))
    write_csv(args.out / "runs.csv", rows)
    write_csv(args.out / "summary.csv", list(summarize(rows)))


if __name__ == "__main__":
    main()

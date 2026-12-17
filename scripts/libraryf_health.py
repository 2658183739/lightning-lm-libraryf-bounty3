#!/usr/bin/env python3
"""Read-only Linux process health sample for a running on-board ROS node."""
import argparse
import json
import math
import os
from pathlib import Path
import platform
import time


def process(proc):
    # comm can contain spaces and parentheses. Field 3 is the first after ')'.
    fields = (proc / "stat").read_text().rsplit(")", 1)[1].split()
    if fields[0] in ("Z", "X"):
        raise RuntimeError("node exited")
    return dict(start=fields[19], ticks=int(fields[11]) + int(fields[12]),
                threads=int(fields[17]), rss_bytes=int(fields[21]) * os.sysconf("SC_PAGE_SIZE"))


def memory_group(proc):
    for line in (proc / "cgroup").read_text().splitlines():
        if line.startswith("0::/"):
            rel = Path(line[4:])
            if ".." not in rel.parts and not rel.is_absolute():
                return Path("/sys/fs/cgroup") / rel
    return None


def group_events(group):
    if group is None:
        return {}
    try:
        return {k: int(v) for k, v in (line.split() for line in
                                       (group / "memory.events").read_text().splitlines())}
    except (OSError, ValueError):
        return {}


def temperatures():
    for zone in Path("/sys/class/thermal").glob("thermal_zone*"):
        try:
            yield zone.name, int((zone / "temp").read_text()) / 1000
        except (OSError, ValueError):
            continue


class Progress:
    """Observe an append-only trajectory without retaining it or reading its contents."""

    def __init__(self, path, timeout):
        self.path, self.timeout = path, timeout
        self.identity = self.last_change = None
        self.size = self.longest = self.advances = 0

    def check(self, now):
        stat = self.path.stat()
        key = stat.st_dev, stat.st_ino
        if self.identity is None:
            self.identity, self.last_change, self.size = key, now, stat.st_size
            return
        if key != self.identity or stat.st_size < self.size:
            raise RuntimeError("trajectory replaced or truncated")
        gap = now - self.last_change
        self.longest = max(self.longest, gap)
        if gap > self.timeout:
            raise RuntimeError("trajectory stopped growing")
        if stat.st_size > self.size:
            self.last_change, self.size = now, stat.st_size
            self.advances += 1


def monitor(pid, seconds, *, warmup=0., progress=None, max_temp=None,
            rss_limit=None, max_growth=None, checkpoint=None):
    proc = Path("/proc") / str(pid)
    first = process(proc)
    group = memory_group(proc)
    before = group_events(group)
    node = (proc / "comm").read_text().strip()
    start = time.monotonic()
    count = threads = rss = 0
    peaks = {}
    baseline = last_fd = first_fd = peak_fd = None
    max_gap = 0.
    previous = start
    problems = set()
    while True:
        sample = process(proc)
        if sample["start"] != first["start"] or memory_group(proc) != group:
            raise RuntimeError("PID reused or memory group changed")
        count += 1
        threads = max(threads, sample["threads"])
        rss = max(rss, sample["rss_bytes"])
        now = time.monotonic()
        max_gap = max(max_gap, now - previous)
        previous = now
        elapsed = now - start
        current = sample["rss_bytes"] / 2**20
        if elapsed >= warmup and baseline is None:
            baseline = current
        if rss_limit is not None and current > rss_limit:
            problems.add("rss_limit")
        if max_growth is not None and baseline is not None and current - baseline > max_growth:
            problems.add("rss_growth")
        try:
            last_fd = sum(1 for _ in (proc / "fd").iterdir())
            if first_fd is None:
                first_fd = last_fd
            peak_fd = max(peak_fd or 0, last_fd)
        except OSError:
            last_fd = None
        if progress:
            progress.check(now)
        zones = dict(temperatures())
        if max_temp is not None:
            if not zones or peaks.keys() - zones.keys():
                problems.add("thermal_data_missing")
            if any(t > max_temp for t in zones.values()):
                problems.add("thermal_limit")
        for zone, value in zones.items():
            peaks[zone] = max(value, peaks.get(zone, value))
        if checkpoint:
            checkpoint(dict(elapsed_s=round(elapsed, 3), rss_mib=round(current, 3),
                            fd=last_fd, threads=sample["threads"], temperature_c=zones or None,
                            trajectory_bytes=progress.size if progress else None,
                            issues=sorted(problems)))
        if elapsed >= seconds:
            break
        time.sleep(min(1., seconds - elapsed))
    after = group_events(group)
    delta = {key: after[key] - before[key] for key in sorted(before.keys() & after.keys())}
    if before.keys() - after.keys() or any(v < 0 for v in delta.values()):
        raise RuntimeError("lost cgroup event counters")
    if delta.get("oom_kill") or delta.get("oom"):
        problems.add("oom")
    if progress and not progress.advances:
        problems.add("no_trajectory_progress")
    ok = not problems
    return dict(ok=ok, node=node, pid=pid, machine=platform.machine(),
                issues=sorted(problems), peak_fd=peak_fd, last_fd=last_fd, initial_fd=first_fd,
                max_sample_gap_s=round(max_gap, 3), warmup_s=warmup,
                rss_baseline_mib=round(baseline, 3), rss_end_mib=round(current, 3),
                rss_change_mib=round(current - baseline, 3),
                longest_unchanged_s=round(progress.longest, 3) if progress else None,
                samples=count, elapsed_s=round(elapsed, 3), peak_threads=threads,
                sampled_peak_rss_mib=round(rss / 2**20, 2),
                mean_cpu_cores=round((sample["ticks"] - first["ticks"]) /
                                     os.sysconf("SC_CLK_TCK") / elapsed, 3),
                zone_peak_c=peaks or None, cgroup_memory_events_delta=delta or None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pid", type=int, help="Linux PID of the node, not its launcher")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--warmup", type=float, default=0., help="seconds before RSS baseline")
    parser.add_argument("--require-arm64", action="store_true")
    parser.add_argument("--trajectory", type=Path, help="existing, append-only TUM output")
    parser.add_argument("--stall", type=float, default=30., help="maximum seconds without file growth")
    parser.add_argument("--max-temp-c", type=float, help="requires readable thermal zones")
    parser.add_argument("--max-rss-mib", type=float)
    parser.add_argument("--max-growth-mib", type=float, help="max rise above post-warmup RSS")
    parser.add_argument("--samples", type=Path, help="new JSONL file, flushed every sample")
    args = parser.parse_args()
    if args.pid < 1 or not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("expected a positive PID and a finite positive duration")
    if not 0 <= args.warmup < args.seconds:
        parser.error("warmup must be nonnegative and shorter than observation")
    for threshold in (args.max_rss_mib, args.max_growth_mib, args.stall, args.max_temp_c):
        if threshold is not None and (not math.isfinite(threshold) or threshold <= 0):
            parser.error("limits must be finite and positive")
    path = None
    try:
        if args.require_arm64 and platform.machine().lower() not in {"arm64", "aarch64"}:
            raise RuntimeError("ARM64 host required")
        progress = Progress(args.trajectory, args.stall) if args.trajectory else None
        if args.samples:
            path = args.samples.open("x", encoding="utf-8", buffering=1)
        result = monitor(args.pid, args.seconds, warmup=args.warmup, progress=progress,
                         max_temp=args.max_temp_c, rss_limit=args.max_rss_mib,
                         max_growth=args.max_growth_mib,
                         checkpoint=(lambda row: print(json.dumps(row), file=path)) if path else None)
    except (OSError, ValueError, RuntimeError, IndexError) as error:
        result = dict(ok=False, pid=args.pid, error=str(error))
    finally:
        if path:
            path.close()
    print(json.dumps(result, sort_keys=True))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

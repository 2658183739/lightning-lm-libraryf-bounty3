"""Opt-in instrumentation for the replay builder's in-memory source strings.

Import this module in the builder. Apply probe_hold.relock(code) just before
building relock.cc and probe_hold.mapping(src) before the natural/fault loop.
No source, build, data, or output files are read or written by these functions.
Only use the result in a disposable diagnostic build, never in production.
"""


def _before(src, marker, code):
    if src.count(marker) != 1:
        raise ValueError(f"Expected one {marker!r}")
    return src.replace(marker, code + "\n" + marker)


def _watch(src, marker, name, extra=""):
    # Log a failure even with no current high-level GapAudit flag. Positive
    # controls show each reached sink immediately after resumption.
    pad = marker[:len(marker) - len(marker.lstrip())]
    return _before(src, marker, f"""{pad}if (RelockPending() || (witness_.last_safe > 0. &&
{pad}    lidar_end_time_ - witness_.last_safe < .55){extra})
{pad}    LOG(INFO) << "HoldSink {name} " << std::setprecision(16) << lidar_end_time_
{pad}              << " " << RelockPending() << " " << witness_.last_safe;""")


def mapping(src):
    src = _before(src, "    console::Odometry(cur_pts,", """    if (RelockPending())
        LOG(INFO) << "HoldFrame " << std::setprecision(16) << lidar_end_time_ << " " << field
                  << " " << trusted_output << " " << CanExport();""")
    src = _watch(src, "        ivox_->AddPoints(scan_down_world_->points);", "seed")
    src = _watch(src, "            grid->AddPoints(points_to_add, parent);", "ivox")
    # Scratch writes are explicitly marked, never counted as main map commits.
    src = src.replace('"HoldSink ivox "', '(grid == ivox_.get() ? "HoldSink ivox " : "HoldSink scratch ")')
    src = _watch(src, "    std::deque<DelayedScan> ready;", "late_entry")
    src = _watch(src, "            recovered_map_.emplace_back(last_kf_,", "late_commit",
                 " || scan.begin <= witness_.last_safe")
    src = _before(src, "            recovered_map_.emplace_back(last_kf_,", """            if (scan.begin <= witness_.last_safe)
                LOG(ERROR) << "HoldLateLeak " << std::setprecision(16) << scan.begin << " " << witness_.last_safe;""")
    src = _watch(src, "            pending_scans_.push_back(std::move(candidate));", "pending_kf")
    src = _before(src, "void LaserMapping::MakeKF() {", "")  # Require a unique function.
    src = src.replace("void LaserMapping::MakeKF() {", """void LaserMapping::MakeKF() {
    if (RelockPending()) LOG(ERROR) << "HoldSink kf " << std::setprecision(16) << lidar_end_time_ << " 1";""")
    return src


def relock(src):
    src = _watch(src, "        r.good = r.output;", "fix")
    return _before(src, "        r.hold = false;", """        LOG(INFO) << "HoldRelease " << std::setprecision(16)
                  << lidar_end_time_ << " " << r.survey << " " << r.seeded << " " << r.votes;""")


def check(lines):
    """Inspect one unfiltered, instrumented log. Absence of held frames fails."""
    from collections import Counter
    counts = Counter()
    for line in lines:
        if "HoldFrame " in line:
            stamp, field, trusted, export = line.split("HoldFrame ", 1)[1].split()[:4]
            counts["hold_frames"] += 1
            if (field, trusted, export) != ("1", "0", "0"):
                counts["unexpected_frame"] += 1
        if "HoldSink " in line:
            name, stamp, held = line.split("HoldSink ", 1)[1].split()[:3]
            if held not in ("0", "1"):
                raise ValueError("Invalid pending flag")
            counts["held_" + name if held == "1" else "open_" + name] += 1
            if held == "1" and name != "scratch":
                counts["held_write_path"] += 1
        counts["late_leak"] += int("HoldLateLeak " in line)
        counts["release"] += int("HoldRelease " in line)
    fail = not counts["hold_frames"] or any(counts[k] for k in ("held_write_path", "unexpected_frame", "late_leak"))
    return dict(counts), fail


if __name__ == "__main__":
    import sys
    counts, failed = check(sys.stdin)
    print(counts)
    raise SystemExit(int(failed))

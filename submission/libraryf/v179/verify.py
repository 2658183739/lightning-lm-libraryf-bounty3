"""Read-only completeness, provenance and consistency checks. This is not an acceptance test."""
import argparse
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

E = Path(__file__).resolve().parent / "evidence"
old = "3a3317f0fc43839b93e9c3f74bb80ee0ac2fcb116a40ee890f62ceee56831978"
new = "6ea10f8274158f9b4d28c18fc0b9fdaf8d9b6231d794cd812e060da63480b396"
run = "21947f8640e83a51de7e16174c9ef67b21f2cbfb5e4a90405a9ef9853da7f3ec"
lib = "0795f89671e25e9f3c869f19746ed6260f88195fe0a317501cd2ccd415798185"

def check(yes, msg):
    if not yes:
        raise RuntimeError(msg)

def table(name, n):
    with (E / (name + ".csv")).open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    check(len(rows) == n, (name, n, len(rows)))
    return rows

def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()

def check_source():
    manifest = E.parent / "runtime.sha256"
    check(digest(manifest) == run, "runtime manifest")
    rows = manifest.read_text(encoding="utf-8").splitlines()
    seen = set()
    for line in rows:
        h, name = line.split("  ", 1)
        relative = Path(name)
        check(not relative.is_absolute() and ".." not in relative.parts and relative not in seen, name)
        f = E.parent.parents[2] / relative
        raw = f.read_bytes()
        check(h == hashlib.sha256(raw).hexdigest() or
              h == hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest(), name)
        seen.add(relative)
    check(len(seen) == 294, "runtime coverage")
    print("Source matches", run)


def check_interiors(sources):
    for name, cases in (("interior", sources), ("interior_live", None)):
        if cases is None:
            rows = table(name, 16)
            check(all(r["continuity"] == "no_alert" for r in rows), "replay continuity")
            expected = {r["suite"] + "/" + r["run"] for r in table("replays", 14)}
            expected.update(("repeat4/online-4", "repeat1/online-1"))
            check({r["test"] for r in rows} == expected and len(expected) == len(rows), name)
        else:
            keys = {k for k, r in cases.items() if r["new_exported"] == "1"}
            rows = table(name, len(keys))
            check({(r["panel"], r["test"]) for r in rows} == keys, name)
        for r in rows:
            arc, p95, peak, limit = [float(r[k]) for k in ("arc_m", "p95_m", "peak_m", "limit_m")]
            check(int(r["matches"]) >= 12 and math.isfinite(arc) and arc > 0 and
                  0 <= p95 <= peak and math.isfinite(peak) and math.isfinite(float(r["drift_m"])) and
                  math.isclose(limit, max(2., .005 * arc)) and r["above_2m"] == str(p95 > 2.) and
                  r["interior_decision"] == ("review" if p95 > limit else "no_alert"), ("height", r["test"]))
            missing, duration = float(r["missing_s"]), float(r["duration_s"])
            end_limit = max(3., .0075 * arc)
            excursion = abs(float(r["drift_m"])) > end_limit
            check(bool(r["height_advisory"]) == (p95 > 2. or excursion), ("advisory", r["test"]))
            endpoint = missing > max(3., .08 * duration) and excursion
            check(0 <= missing and 0 < duration and math.isfinite(missing + duration) and
                  math.isclose(float(r["endpoint_limit_m"]), end_limit) and
                  r["endpoint_alert"] == str(endpoint) and
                  r["decision"] == ("review" if p95 > limit or endpoint else "no_alert"), ("endpoint", r["test"]))
            if cases is not None:
                source = cases[(r["panel"], r["test"])]
                check(r["reference_max_m"] == source["new_saved_max"] and
                      int(r["matches"]) >= int(source["new_saved_n"]) > 0, ("reference", r["test"]))
        print(name, "review", sum(r["decision"] == "review" for r in rows), "/", len(rows))


def check_surveys():
    for name, n, p, q, together in (("long", 435, 423, 425, 413), ("pilot", 232, 232, 232, 232)):
        rows = table("survey_" + name, n)
        check(len({(r["test"],r["stamp"]) for r in rows}) == n, "duplicate survey")
        for v, total in (("old", p), ("new", q)):
            key = v + "_ms"
            periods = [float(r[key]) for r in rows if r[key]]
            check(len(periods) == total and all(0 < d < 5000 for d in periods), "search timings")
            if name == "long":
                for item in table("island", 20):
                    if item["version"] != v:
                        continue
                    group = [r for r in rows if r["test"] == item["test"] and r[key]]
                    check(len(group) == int(item["surveys"]) and
                          sum(int(r[v+"_seed"]) for r in group) == int(item["seeds"]) and
                          abs(sum(float(r[key]) for r in group) - float(item["search_sum_ms"])) < .002,
                          (v, item["test"]))
        common = [r for r in rows if r["old_ms"] and r["new_ms"]]
        check(len(common) == together, name)
        for r in common:
            equal = all(r["old_"+k] == r["new_"+k] for k in "fit rival seed x y z yaw paired sight".split())
            check(r["equal_except_time"] == str(int(equal)) and (name == "long" or equal), r["test"])
        changes = [r["test"] for r in common if r["old_seed"] != r["new_seed"]]
        check(changes == (["loss121","loss142","loss160"] if name == "long" else []), changes)
        for v in ("old","new"):
            values = sorted(float(r[v+"_ms"]) for r in common)
            at = .95 * (together-1)
            a = int(at)
            print(name, v, together, "paired ms median/p95/max", statistics.median(values),
                  values[a] + (at-a)*(values[a+1]-values[a]), values[-1])


def check_new(long, paired, replays):
    check_surveys()
    # Count regressions explicitly. Changing the polling schedule can cost usable poses.
    deltas = {t: int(r["new_trusted_post"]) - int(r["old_trusted_post"]) for t, r in long.items()}
    check({k: n for k, n in deltas.items() if n} == {"loss121": -13, "loss142": 6, "loss160": -6},
          ("trusted pose changes", deltas))
    for t, diff in deltas.items():
        r = long[t]
        wait = float(r["new_wait"]) - float(r["old_wait"])
        first = float(r["new_first_output"]) - float(r["old_first_output"])
        check((diff == 0 and wait == first == 0) or (wait * diff < 0 and first * diff < 0), t)
    print("Long outages, trusted post-gap frames delta", sum(deltas.values()), deltas)
    pilot = table("pilot", 10)
    runs = {(r["version"], r["test"]): r for r in pilot}
    for v, starts in (("control", (142,267,330,349)), ("pilot", (142,151,180,267,330,349))):
        for start in starts:
            name = "loss" + str(start)
            r = runs[v, name]
            check(r["mask"] == long[name]["mask"] and r["sequence"] == long[name]["sequence"]
                  and (r["library"] == new) == (v == "pilot") and int(r["seeds"]) >= 1, name)
            if v == "control":
                candidate = runs["pilot", name]
                # The first pilot and its rebuilt control ran on different
                # cores. Use it for outcomes only. Keep the times visible.
                check(all(r[k] == candidate[k] for k in ("config","fused_points"))
                      and r["cpu"] != candidate["cpu"], ("early pilot", name))
    pinned = {(r["version"], r["test"]): r for r in table("pinned", 8)}
    for start, cpu in zip((142,267,330,349), ("0","2","4","6")):
        name = "loss" + str(start)
        control, candidate = [pinned[v,name] for v in ("control","pilot")]
        check(control["cpu"] == candidate["cpu"] == cpu and control["exe"] == candidate["exe"],
              ("paired core", name))
        for case in (control,candidate):
            early = runs[case["version"],name]
            check(all(case[k] == early[k] for k in early
                      if k not in ("cpu","elapsed","search_sum_ms","max_search_ms")),
                  ("repeat decision", name, case["version"]))
        check(float(candidate["search_sum_ms"]) < float(control["search_sum_ms"]), ("pinned",name))
    chords = {(r["outage"], r["group"]): r for r in table("chords50", 16)}
    for name in ("142","151","180","267"):
        a, b, c, d = [chords[name, g] for g in ("paired_old","paired_new","added","lost")]
        check(int(a["count"]) == int(b["count"]) > 0 and int(c["count"]) > 0 and int(d["count"]) == 0
              and float(b["max_m"]) < float(a["max_m"]) and
              all(0 <= float(r["median_m"]) <= float(r["p95_m"]) <= float(r["max_m"]) for r in (a,b,c)),
              ("matched and additional windows", name))
    vetoes = table("veto", 7)
    withheld = {(r["panel"],r["test"]): r for r in paired
                if r["new_exported"] == "0" and r["old_exported"] == "1"}
    check({(v["panel"],v["test"]) for v in vetoes} == set(withheld), "additional vetoes")
    for v in vetoes:
        pair = withheld[v["panel"],v["test"]]
        check(v["enforced"] == "1" and v["status"] == "paired-height-drift" and
              v["status"] in pair["new_blocked"] and v["prior_max_m"] == pair["old_saved_max"] and
              abs(float(v["gravity_drift"])) > max(3., .0075*float(v["arc"])), v["test"])
    heights = {r["test"]:r for r in table("heights", 16)}
    expected = {r["suite"]+"/"+r["run"] for r in replays} | {"repeat1/online-1","repeat4/online-4"}
    check(set(heights) == expected, "map height coverage")
    for t, r in heights.items():
        check(0 <= float(r["max_dt_s"]) <= 1e-5 and
              abs(float(r["vertical_map_m"]) - float(r["vertical_level_m"]) -
                  float(r["gravity_drift_m"])) < 1e-6, t)
    data = json.loads((E/"decomposition.json").read_text())
    for v in ("178", "179"):
        for test in ("library/offline-4","library-live/online-4"):
            r = data[v+"/"+test]
            check(r["keyframes"] == 3900 and r["max_dt_s"] == 0 and r["integrated_raw_peak_m"] < 1e-6
                  and r["sampled_raw_peak_m"] < .01 and math.isclose(
                      r["map_minus_raw_m"] + r["raw_minus_level_m"], r["map_dz_m"] - r["level_dz_m"])
                  and math.isclose(r["projected_map_m"] - r["level_dz_m"], r["gravity_drift_m"])
                  and 18.7 < r["native_peak_m"] < 18.71 and 2.37 < r["gravity_peak_m"] < 2.38,
                  ("height decomposition", v, test))
            for k in ("native_peak_m","gravity_peak_m","gravity_drift_m"):
                check(math.isclose(r[k], float(heights[test][k]), abs_tol=1e-5), (v, test, k))
            check(heights[test]["height_handoff"] == "review", ("release gate", test))
    timing = table("finish", 6)
    for v in ("178", "179"):
        group = [r for r in timing if r["version"] == v]
        check({(r["group"],r["test"]) for r in group} == {
              ("suite","library/offline-4"),("repeat","library/offline-4"),
              ("suite","library-live/online-4")}, "finish coverage")
        for r in group:
            stages = [float(r[k+"_s"]) for k in ("wide","fit","reproject","keyframe","cloud","saved")]
            check(stages == sorted(stages) and 0 < stages[0] <= stages[-1] < 1000 and
                  (r["library"] == lib) == (v == "179") and (r["runtime"] == run) == (v == "179"),
                  ("finish stages", r["test"]))


def tests():
    paired = table("paired", 154)
    panels = {"gate": 7, "long": 10, "end": 5, "near": 14, "shift": 30, "extra": 12,
              "fresh": 16, "holdout": 16, "unseen-rc": 12, "future-rc": 16, "blind-rc": 16}
    by_case = {(r["panel"], r["test"]): r for r in paired}
    check(len(by_case) == len(paired), "duplicate case")
    for panel, n in panels.items():
        check(sum(p == panel for p, _ in by_case) == n, panel)
    check(len({r["mask"] for r in paired if r["panel"] not in ("gate", "long", "near", "end")}) == 118,
          "distinct shifted masks")
    for key, r in by_case.items():
        check(r["old_library"] == old and r["new_library"] == new, key)
        for field in ("sequence", "mask"):
            if field == "mask" and key == ("gate", "clean"):
                check(not r[field] and int(r["omitted"]) == 0, "clean input")
                continue
            check(len(r[field]) == 64 and int(r[field], 16) >= 0, key)
        for side in ("old_", "new_"):
            check(r[side+"exported"] in ("0","1") and
                  (r[side+"exported"] == "1") == bool(r[side+"saved_max"]), key)
            check(0 <= int(r[side+"trusted"]) <= int(r[side+"frames"]), key)
    angles = table("attitude", 29)
    check({(r["panel"], r["test"]) for r in angles} ==
          {k for k in by_case if k[1].startswith("imu6")}, "attitude cases")
    for r in angles:
        check(int(r["n"]) >= int(r["n_late"]) > 0 and all(
              math.isfinite(float(x)) for k,x in r.items() if k.startswith(("old_", "new_"))), r["test"])
    gaps = {k for k in by_case if k[0] in ("long", "end", "near")}
    post = table("post_gap", 428)
    expected = {(p, t, v, output, method) for p, t in gaps for v in ("old", "new")
                for output in ("front", "trusted", "level_vs_map", "saved")
                if output != "saved" or by_case[p,t][v+"_exported"] == "1"
                for method in ("exact", "interpolated")}
    check(len(expected) == len(post) and expected == {
        tuple(r[k] for k in ("panel","test","version","output","method")) for r in post}, "gap coverage")
    for r in post:
        check((int(r["n"]) > 0) == bool(r["peak"]), "missing peak")
    islands = table("island", 20)
    long = {k[1]: by_case[k] for k in gaps if k[0] == "long"}
    local = {r["test"]: r for r in table("local", 10)}
    check(set(local) == set(long), "sparse local geometry coverage")
    check({(r["version"], r["test"]) for r in islands} ==
          {(v, t) for t in long for v in ("old", "new")}, "local maps")
    for r in islands:
        if r["version"] == "new":
            obs = local[r["test"]]
            check((int(r["local_grids"]) > 0) == (int(r["await_frames"]) > 0)
                  and obs["grids"] == r["local_grids"]
                  and obs["step_pairs"] == r["length_checks"]
                  and obs["step_max_m"] == r["length_abs_max_m"]
                  and (int(obs["origin_pairs"]) > 0) == bool(obs["origin_max_m"]) and
                  0 <= int(r["fused_points"]) <= int(r["staged_points"]), r["test"])
            if int(r["fused_points"]):
                check(int(r["followups"]) >= 3 and r["quarantined"] == "0", r["test"])
    cover = table("coverage", 10)
    check({r["test"] for r in cover} == set(long), "long cases")
    for c in cover:
        r = long[c["test"]]
        check(abs(float(c["wait_s"])-float(r["new_wait"])) < 1.e-5 and
              abs(float(c["first_output_s"])-float(r["new_first_output"])) < 1.e-5 and
              min(int(r["new_trusted_post"]), int(r["old_trusted_post"])) > 0, c["test"])
    for start in (180, 330, 349):
        probe = json.loads((E / f"probe-179-{start}.json").read_text())
        t = "loss" + str(start)
        r = long[t]
        check(probe["test"] == t and probe["library"] == lib and probe["mask"] == r["mask"]
              and probe["tmp_removed"] and probe["witness"] == 1 and
              int(probe["trusted"]) == int(r["new_trusted"]) and
              abs(float(probe["wait"])-float(r["new_wait"])) < 1.e-5, t)
        check(bool(probe["blocked"]) == (start == 180) and
              bool(probe["has_cloud"]) == (start != 180) and
              bool(probe["files"]) == (start != 180) and
              bool(probe["status"]) == (start == 180), t)
        pts = {"loss330": 659, "loss349": 663}.get(t, 0)
        check(probe["commits"] == ([[4,pts]] if pts else []), t)
    routes = table("route", 154)
    interval = {r["test"]: r for r in table("blind_interval", 3)}
    check(set(interval) == {"loss330", "loss349", "loss351"}, "interval IDs")
    for row in routes:
        if row["panel"] != "long" or row["test"] not in interval:
            continue
        mark = interval[row["test"]]
        check(row["continuity"] == "review" and mark["post_exact"] == "0"
              and int(mark["post_bracket"]) > 0 and float(mark["peak_lead_to_gap_s"]) > 0
              and int(mark["exact_count"]) == int(row["matches"])
              and abs(float(mark["exact_peak_m"]) - float(row["maximum"])) < 1e-5
              and abs(float(mark["sensor_gap_s"]) - float(row["max_sensor_break_s"])) < 1e-5
              and abs(float(mark["longest_kf_interval_s"]) - float(row["max_keyframe_gap_s"])) < 1e-5,
              ("interval alignment", mark, row))
    sources = by_case
    check(len(sources) == len(routes) and
          set(sources) == {(r["panel"], r["test"]) for r in routes}, "route coverage")
    check_interiors({k: r for k, r in sources.items() if k not in gaps})
    for row in routes:
        r = sources[row["panel"], row["test"]]
        if r["new_exported"] == "0":
            check(row["previous"] == row["decision"] == row["continuity"] == "no_export" and
                  int(row["matches"]) == 0 and not row["maximum"], "unavailable route")
            continue
        before = "hold" if float(r["new_fraction"] or 0) > 1. else "other_checks_required"
        gap = float(row["max_keyframe_gap_s"])
        span = float(row["max_sensor_break_s"])
        crossing = float(row["crossing_s"])
        ratio = float(row["min_followup_ratio"]) if row["min_followup_ratio"] else None
        check(ratio is None or (math.isfinite(ratio) and ratio >= 0. and span > 5.), row)
        review = crossing > 20. or (ratio is not None and ratio < 3.)
        check(math.isfinite(gap) and gap > 0 and math.isfinite(span) and span >= 0 and
              0. <= crossing <= gap and (not crossing or span > 20.) and
              row["continuity"] == ("review" if review else "no_alert"),
              ("continuity", row))
        counts = json.loads(row["quarters"])
        peak = float(row["maximum"])
        check(len(counts) == 4 and all(type(c) is int and c >= 0 for c in counts)
              and sum(counts) == int(row["matches"]) == int(r["new_saved_n"])
              and abs(peak - float(r["new_saved_max"])) < 1.e-5, ("route metrics", row))
        flag = ("disagreement" if peak > 2. else
                "insufficient" if not all(counts) or sum(counts) < 12 else "no_alert")
        check(row["decision"] == flag and row["previous"] == before, ("route decision", row))

    rows = table("replays", 14)
    keys = {(r["suite"], r["run"]) for r in rows}
    check(len(keys) == 14, "duplicate replay")
    for r in rows:
        check(r["revision"] == "v1.79.0-rc1" and r["library"] == lib, r["run"])
        for sensor in ("lidar", "imu"):
            check(int(r[sensor+"_input"]) == int(r[sensor+"_worker"]) > 0, (sensor, r["run"]))
        check(int(r["overflow_events"]) == int(r["zero_matches"]) == 0, r["run"])
    maps = table("maps", 14)
    check({(r["suite"], r["run"]) for r in maps} == keys, "map coverage")
    for r in maps:
        check(int(r["tile_points"]) == int(r["global_points"]) > 0 and 0 <= float(r["iou25"]) <= 1,
              ("map", r["run"]))
    sub = table("subscribers", 10)
    for v in ("178", "179"):
        qr = [r for r in sub if r["version"] == v]
        check(len(qr) == 5, v)
        for r in qr:
            check(int(r["delivered"]) == int(r["logged"]) > 0 and all(int(r[k]) == 0 for k in
                  ("missing", "extra", "invalid", "nonpositive_sensor", "nonpositive_monotonic", "nonpositive_logged")),
                  ("subscriber", r["run"], v))
            if v == "179":
                check(r["runtime"] == run and r["library"] == lib, "subscriber build")
        print(v, "poses", sum(int(r["delivered"]) for r in qr), "max ms", max(float(r["monotonic_max_ms"]) for r in qr))
    expected_live = {("workstation","online-1"), ("workstation","online-4"),
                     ("library-live","online-4"), ("repeat1","online-1"), ("repeat4","online-4")}
    check({(r["suite"],r["run"]) for r in sub if r["version"]=="179"} == expected_live,
          "live coverage")
    for t, n in (("workstation",5),("single",7),("library",1),("library-live",1),("repeat1",1),("repeat4",1)):
        q = json.loads((E/(t+".json")).read_text(encoding="utf8"))
        check(len(q["rows"]) == n, t)
        if t in ("repeat1","repeat4"):
            # Online-only repeats have no suite-wide check. Match the per-run
            # manifest from the subscriber and the corresponding primary run.
            row = q["rows"][0]
            live, = [s for s in sub if s["version"] == "179" and s["suite"] == t]
            original, = [s for s in rows if s["suite"] == "workstation" and s["run"] == live["run"]]
            config, = [s for s in table("live_configs", 2) if s["run"] == row["run"]]
            check(row["run"] == live["run"] and row["revision"] == original["revision"] and
                  row["library"] == live["library"] == lib and live["runtime"] == run and
                  row["config"] == config["repeat"] and original["config"] == config["original"] and
                  config["normalized_primary"] == config["normalized_repeat"] and
                  config["manifest_primary"] == config["manifest_repeat"] == run and
                  row["cpus"] == original["cpus"] and row["player"] == original["player"] and
                  row["corrections"] == int(live["delivered"]) and
                  row["raw_log_intervals"]["nonpositive"] == int(live["wall_nonpos"]) and
                  "|".join(row["flags"]) == live["flags"], "repeat qualification " + t)
            for sensor in ("imu", "lidar"):
                check(row[sensor+"_worker"] == row[sensor+"_input"] == int(original[sensor+"_input"]),
                      (t, sensor))
        if t not in ("repeat1","repeat4") or q["environment"] is not None:
            check(q["environment"]["runtime"] == run and q["environment"]["library"] == lib, "qualification " + t)
        print(t, q["status"], [r["flags"] for r in q["rows"] if r["flags"]])
    memory = table("memory", 10)
    for live in sub:
        m, = [r for r in memory if all(live[k] == r[k] for k in ("suite", "run", "version"))]
        peak = float(m["whole_hwm_mib"])
        during = float(m["poses_hwm_mib"])
        check(int(m["n"]) == int(live["delivered"]) and
              math.isclose(float(live["hwm_mib"]), peak, abs_tol=.002) and
              0 < during <= peak and float(m["sample_age_ms"]) >= 0 and
              math.isclose(peak - during, float(m["after_increment_mib"]), abs_tol=.002) and
              0 < float(m["first_peak_minus_last_pose_s"]) <= float(m["end_minus_last_pose_s"]),
              ("memory", live["version"], live["suite"], live["run"]))
    bins = table("live_windows", 109)
    live, = [r for r in sub if r["version"] == "179" and r["suite"] == "library-live"]
    main = [int(b["arrival_count"]) for b in bins]
    check([int(b["start_s"]) for b in bins] == list(range(10, 1100, 10)) and
          len(main) == int(live["interior_10s"]) and 0 < min(main) == int(live["min_per_10s"]) and
          max(main) == int(live["max_per_10s"]), "subscriber windows")
    print("Empty kit windows", [b["start_s"] for b in bins if int(b["kit_wall_count"]) == 0])
    loc = table("localize", 3)
    check({r["run"] for r in loc} == {"offline-4", "drop2-4", "drop6-4"} and
          all(r["exitcode"] == r["nonincreasing"] == "0" and r["valid"] == "1484" and
              r["unchanged_files"] == "12" and 0 < float(r["max_gap_s"]) <= .501 and
              0 < float(r["first_minus_first_db_s"]) <= 1.086 for r in loc), "localization")
    stairs = table("stair", 3)
    check({r["stream"]: int(r["n"]) for r in stairs} == {"raw": 81, "gravity": 81, "global_loc": 79}
          and all(r["nonincreasing"] == "0" and 0 < float(r["max_gap_s"]) < .201 for r in stairs),
          "stair time continuity")
    frames = {r["stream"]: r for r in stairs}
    check(math.isclose(float(frames["gravity"]["dz"]),
                       float(frames["raw"]["raw_projected_on_first_up_m"]), abs_tol=1e-6),
          "stair vertical axes")

    check_new(long, paired, rows)
    q = json.loads((E/"handoff.json").read_text(encoding="utf8"))
    check(len(q) == 9 and q[-1]["actual"] == q[0]["actual"] != q[1]["actual"] and
          sum(bool(r["rejection"]) for r in q) == 2, "rollback")
    print("Evidence checks complete. Review flags remain independent.")

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--source", action="store_true")
    p.add_argument("--hashes", action="store_true")
    cfg = p.parse_args()
    if cfg.hashes:
        for line in (E.parent/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
            h, name = line.split("  ", 1)
            check(digest(E.parent/name) == h, name)
    check_source()
    if not cfg.source:
        tests()

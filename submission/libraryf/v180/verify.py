"""Read-only completeness, provenance and consistency checks. This is not an acceptance test."""
import argparse
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

E = Path(__file__).resolve().parent / "evidence"
old = "6ea10f8274158f9b4d28c18fc0b9fdaf8d9b6231d794cd812e060da63480b396"
new = "39f64c49ab596029e25a0af01e4659c2b0d40bb298b465d9e7d11387e4555dd9"
run = "84d73b5d313c5f30377b4a55db026d124775c0a2e5b5b4ad0c0a28b1e5d1ef31"
lib = "91355356a64747f175356e184a0a80e3c996f1c32ad0070acc20c53552b0d2dd"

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


def tests():
    paired = table("paired", 154)
    panels = {"gate": 7, "long": 10, "end": 5, "near": 14, "shift": 30, "extra": 12,
              "fresh": 16, "holdout": 16, "unseen-rc": 12, "future-rc": 16, "blind-rc": 16}
    by_case = {(r["panel"], r["test"]): r for r in paired}
    check(len(by_case) == len(paired), "duplicate case")
    admitted = {(p, k): r for (p, k), r in by_case.items()
                if r['old_exported'] == "0" and r['new_exported'] == "1"}
    clouds = table("readmitted", 7)
    expected_controls = {("single", t) for t in ("offline-1", "lidar6-1", "drop6-1")}
    check(len(admitted) == 4 and {(r['panel'], r['test']) for r in clouds}
          == set(admitted) | expected_controls, "additional full maps")
    for r in clouds:
        key = (r["panel"], r["test"])
        if key in admitted:
            check((r["sequence"], r["library"]) == (admitted[key]["sequence"], new), key)
        check(int(r["points"]) > 0 and len(bytes.fromhex(r["pcd_sha256"])) == 32, key)
        for size in ("25", "50"):
            common, union = int(r["common"+size]), int(r["union"+size])
            check(0 < common <= union and round(common/union, 6) == float(r["iou"+size]), key)
            if r["test"] == "offline-1":
                check(common == union, key)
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
    expected = {(p, t, v, output, method) for p, t in gaps for v in ("old", "new")
                for output in ("front", "trusted", "level_vs_map", "saved")
                if output != "saved" or by_case[p,t][v+"_exported"] == "1"
                for method in ("exact", "interpolated")}
    post = table("post_gap", len(expected))
    check(len(expected) == len(post) and expected == {
        tuple(r[k] for k in ("panel","test","version","output","method")) for r in post}, "gap coverage")
    for r in post:
        check((int(r["n"]) > 0) == bool(r["peak"]), "missing peak")
    islands = table("island", 20)
    long = {k[1]: by_case[k] for k in gaps if k[0] == "long"}
    by_track = {r["test"]: r for r in table("tracks", 10)}
    timeline = {(r["version"], r["test"]): r for r in islands}
    check(set(by_track) == set(long) and len(timeline) == 20, "independent trajectory coverage")
    returned = {(r["version"], r["test"]): r for r in table("resumption", 20)}
    check(set(returned) == set(timeline), "outgoing pose evidence")
    for (side, name), row in returned.items():
        check(row["sequence"] == long[name]["sequence"] and
              math.isclose(float(row["state_s"]), float(timeline[side, name]["wait_s"]), abs_tol=.00001)
              and 0 < float(row["state_s"]) <= float(row["first_pose_s"]) < float(row["confirm5_s"])
              and float(row["followup_s"]) >= float(row["confirm5_s"]) - float(row["first_pose_s"])
              and 1 <= int(row["first5_matched"]) <= 5 <= int(row["matched"]) <= int(row["observed"])
              and 0 <= float(row["first5_max_m"]) <= float(row["worst_m"])
              and 0 <= float(row["first5_max_deg"]) <= float(row["worst_deg"]) <= 180,
              ("recovery output", side, name))
    changes = []
    for t, tr in by_track.items():
        n = int(tr["paired"])
        check(tr["sequence"] == long[t]["sequence"] and 0 <= n <= min(
              int(tr["old_points"]), int(tr["new_points"])), t)
        for v in ("old", "new"):
            side = timeline[v, t]
            check(side["probe_equal"] == "1" and math.isclose(float(side["wait_s"]),
                  float(long[t][v+"_wait"]), abs_tol=1e-5) and
                  math.isclose(float(side["wait_s"]) - float(side["entry_s"]),
                               float(side["since_entry_s"]), abs_tol=2e-5), ("witness", t))
            check(int(side["local_grids"]) == int(tr[v+"_grids"]) and
                  int(side["fused_points"]) <= int(side["staged_points"]) and
                  (int(side["fused_points"]) == 0 or int(side["followups"]) >= 4), t)
            # The lag refers to local frame indices. Unmatched interior timestamps
            # remove candidate pairs but do not compress the frame index.
            count = float(tr[v+"_roll_count"])
            bound = max(0, min(n-int(tr["segments"]), int(tr[v+"_points"])-50))
            check(count.is_integer() and 0 <= count <= bound and
                  bool(tr[v+"_roll_p95"]) == bool(tr[v+"_roll_max"]) == (count > 0) and
                  bool(tr[v+"_origin_max"]) == (n > 0), t)
            total = 0
            for band in ("under30", "from30"):
                m = int(tr[v+"_"+band+"_pairs"])
                check(m >= 0 and m == int(tr["old_"+band+"_pairs"]) and
                      bool(tr[v+"_"+band+"_rmse"]) == (m > 0), (t, band))
                total += m
            check(total <= n*(n-1)//2 and (total == n*(n-1)//2) == (int(tr["segments"]) <= 1)
                  and (n < 300 or int(tr[v+"_from30_pairs"]) > 0), (t, "segment pairs"))
            for k in ("origin_max", "roll_max", "roll_p95", "shape_max", "shape_rmse",
                      "under30_rmse", "from30_rmse"):
                val = tr[v+"_"+k]
                if val:
                    check(math.isfinite(float(val)) and float(val) >= 0, (t, k))
        if n >= 300:
            changes.append(tuple(float(tr["new_"+k]) < float(tr["old_"+k])
                                 for k in ("origin_max", "roll_p95", "shape_rmse", "from30_rmse")))
    check(len(changes) == 7, "long matched segments")
    print("Origin, rolling p95, shape RMSE, 30s+ chord RMSE improvements out of 7",
          list(map(sum, zip(*changes))))
    with (E/"survey_long.csv").open(encoding="utf8", newline="") as f:
        trials = list(csv.DictReader(f))
    check(len({(r["test"],r["stamp"]) for r in trials}) == len(trials) and
          {r["test"] for r in trials} == set(long), "search timestamps")
    for (v, t), item in timeline.items():
        costs = [float(r[v+"_ms"]) for r in trials if r["test"] == t and r[v+"_ms"]]
        check(len(costs) == int(item["surveys"]) and
              abs(sum(costs)-float(item["search_sum_ms"])) < .01 and
              abs(max(costs)-float(item["max_search_ms"])) < .01, ("search cost", t))
    ref = "cdf5d75a4826c639a559281ecc04802c58e1e82ff922e540eafb0c6ef2888664"
    repeated = {(r["version"], r["test"]):r for r in table("search_repeat", 6)}
    for t in ("loss121", "loss142", "loss330"):
        for side, code in (("old", ref), ("new", new)):
            row = repeated[side, t]
            check(row["sequence"] == long[t]["sequence"] and row["library"] == code
                  and row["survey_and_poses_equal"] == "1" and row["cpu"] == "6"
                  and row["omp"] == repeated["old", t]["omp"]
                  and row["exported"] == long[t][side + "_exported"]
                  and row["surveys"] == timeline[side, t]["surveys"]
                  and 0 < float(row["cpu_s"]) < math.inf
                  and 0 < float(row["median_ms"]) <= float(row["peak_ms"])
                  <= float(row["search_ms"]) < float(row["elapsed_s"]) * 1000,
                  (t, side, "serialized global search"))
    checks = {(r["panel"], r["test"]):r for r in table("height_checks", 125)}
    check(set(checks) == set(by_case)-gaps, "projected heights")
    for key, r in checks.items():
        for v in ("old","new"):
            check(r[v+"_exported"] == by_case[key][v+"_exported"], ("height", key))
    extended = {(r["test"], r["version"]): r for r in table("extended", 6)}
    for key in ("loss90", "loss218", "loss337"):
        a, b = (extended[key, v] for v in ("old", "new"))
        check(a["sequence"] == b["sequence"] and len(a["sequence"]) == 64 and
              a["gap_s"] == b["gap_s"] and 45 <= float(a["gap_s"]) < 45.4, (key, "gap input"))
        for r in (a, b):
            check(r["exported"] == "False" and
                  0 < float(r["state_s"]) < float(r["first_pose_s"]) < float(r["confirm5_s"]) and
                  0 < int(r["first5_matched"]) <= 5 <= int(r["matched"]) <= int(r["observed"]) and
                  0 <= float(r["first5_max_m"]) <= float(r["worst_m"]) < math.inf and
                  0 <= float(r["first5_max_deg"]) <= float(r["worst_deg"]) <= 180, (key, r["version"]))
        probe = json.loads((E / f"gap45-180-{key[4:]}.json").read_text())
        check(probe["test"] == key and probe["seconds"] == 45 and probe["sequence"] == b["sequence"]
              and probe["library"] == lib and probe["tmp_removed"] and probe["status"] == 1
              and probe["blocked"] and not probe["has_cloud"] and probe["files"] == 0, (key, "save veto"))
        check(probe["merges"] == [[int(b[field]) for field in ("tracked", "votes", "proposed_points")]],
              (key, "proposed transfer"))
        if key == "loss337":
            check([int(r["applied_points"]) for r in (a,b)] == [1178,1576] and
                  all(r["save_veto"] == "quarantine level-coverage" and
                      r["applied_points"] == r["proposed_points"] and int(r["followups"]) >= 3
                      for r in (a,b)), (key, "online transfer audit"))
            check(probe["merges"] == [[68, 8, 1576]] and probe["commits"] == [[3, 1576]]
                  and probe.get("save_veto") == "level-coverage", (key, "online transfer before veto"))
        else:
            check(not probe["commits"] and all(r["save_veto"] == "prior quarantine" and
                  int(r["applied_points"]) == 0 for r in (a,b)), (key, "unexpected online transfer"))
        ts = [p[0] - probe["hold"] for p in probe["post"]]
        check(len(ts) == int(b["observed"]) and all(y > x for x, y in zip(ts, ts[1:]))
              and abs(probe["wait"] - float(b["state_s"])) < 1.e-5
              and abs(ts[0] - float(b["first_pose_s"])) < .001
              and abs(ts[4] - float(b["confirm5_s"])) < .001, (key, "production poses"))
    pre = table("pilot", 9)
    check(len({(r["panel"],r["test"]) for r in pre}) == len(pre), "repeated pilot")
    for r in pre:
        target = by_case[r["panel"],r["test"]]
        check(r["library"] == new and r["sequence"] == target["sequence"] and
              r["new_exported"] == target["new_exported"] and
              r["old_exported"] == target["old_exported"], "initial failure retest")
    check(by_case["holdout","lidar6_early59"]["new_exported"] == "0" and
          by_case["unseen-rc","lidar6_early60"]["new_exported"] == "0", "negative controls")
    for start in (180, 330, 349):
        probe = json.loads((E / f"probe-180-{start}.json").read_text())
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
        pts = int(timeline["new",t]["fused_points"])
        check(probe["commits"] == ([[4,pts]] if pts else []), t)
    routes = table("route", 154)
    route_index = {(r["panel"], r["test"]): r for r in routes}
    active = {key for key, r in by_case.items() if r["new_exported"] == "1"}
    coverage = table("coverage", len(active) * 2)
    check({(r["panel"], r["test"], r["direction"]) for r in coverage} ==
          {(p, k, d) for p, k in active for d in ("to_clean", "from_clean")}, "two directions")
    revealed = set()
    for r in coverage:
        key = r["panel"], r["test"]
        n = int(r["exact"])
        check(n == int(by_case[key]["new_saved_n"]) and n + int(r["extra"]) +
              int(r["missing"]) == int(r["total"]), ("coverage", key))
        for name in ("total", "exact", "extra"):
            check(sum(int(r[f"q{q}_{name}"]) for q in range(1, 5)) == int(r[name]), (key, name))
        if n:
            check(abs(float(r["exact_peak_m"]) - float(by_case[key]["new_saved_max"])) < 1e-6
                  and float(r["exact_peak_m"]) <= float(r["peak_m"]) <= float(r["peak_endpoint_m"]),
                  ("distance", key))
            if float(r["exact_peak_m"]) <= 2. < float(r["peak_m"]):
                revealed.add(key)
                check(route_index[key]["decision"] == "insufficient", ("incomplete support", key))
        if key in admitted:
            check(float(r["peak_endpoint_m"]) < 2. and int(r["q4_extra"]) > 0, ("admission", key))
    check(revealed == {("shift", "drop2_early55"), ("blind-rc", "lidar2_early85")}, "counterexamples")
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
        check(r["revision"] == "v1.80.0-rc1" and r["library"] == lib, r["run"])
        for sensor in ("lidar", "imu"):
            check(int(r[sensor+"_input"]) == int(r[sensor+"_worker"]) > 0, (sensor, r["run"]))
        check(int(r["overflow_events"]) == int(r["zero_matches"]) == 0, r["run"])
    maps = table("maps", 14)
    check({(r["suite"], r["run"]) for r in maps} == keys, "map coverage")
    for r in maps:
        check(int(r["tile_points"]) == int(r["global_points"]) > 0 and 0 <= float(r["iou25"]) <= 1,
              ("map", r["run"]))
    sub = table("subscribers", 10)
    for v in ("179", "180"):
        qr = [r for r in sub if r["version"] == v]
        check(len(qr) == 5, v)
        for r in qr:
            check(int(r["delivered"]) == int(r["logged"]) > 0 and all(int(r[k]) == 0 for k in
                  ("missing", "extra", "invalid", "nonpositive_sensor", "nonpositive_monotonic", "nonpositive_logged")),
                  ("subscriber", r["run"], v))
            if v == "180":
                check(r["runtime"] == run and r["library"] == lib, "subscriber build")
        print(v, "poses", sum(int(r["delivered"]) for r in qr), "max ms", max(float(r["monotonic_max_ms"]) for r in qr))
    expected_live = {("workstation","online-1"), ("workstation","online-4"),
                     ("library-live","online-4"), ("repeat1","online-1"), ("repeat4","online-4")}
    check({(r["suite"],r["run"]) for r in sub if r["version"]=="180"} == expected_live,
          "live coverage")
    for t, n in (("workstation",5),("single",7),("library",1),("library-live",1),("repeat1",1),("repeat4",1)):
        q = json.loads((E/(t+".json")).read_text(encoding="utf8"))
        check(len(q["rows"]) == n, t)
        if t in ("repeat1","repeat4"):
            # Online-only repeats have no suite-wide check. Match the per-run
            # manifest from the subscriber and the corresponding primary run.
            row = q["rows"][0]
            live, = [s for s in sub if s["version"] == "180" and s["suite"] == t]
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
    study = {(r["version"], r["mode"]): r for r in table("online_audit", 4)}
    check(set(study) == {("179","suite"), ("180","suite"), ("180","default"), ("180","arena2")},
          "online coverage")
    for (v, mode), r in study.items():
        check((r["library"] == lib) == (v == "180") and (r["runtime"] == run) == (v == "180")
              and 0 < float(r["subscriber_p99_ms"]) <= float(r["subscriber_max_ms"])
              and (float(r["subscriber_max_ms"]) > 500) == (int(r["over_500ms"]) > 0)
              and int(r["n"]) == 5452 and int(r["missing"]) == int(r["extra"]) == int(r["invalid"]) == 0
              and 0 <= int(r["index_at_max"]) < int(r["n"])-1 and float(r["cross_ms"]) > 0
              and 0 < float(r["poses_hwm_mib"]) <= float(r["whole_hwm_mib"]),
              ("online replay", v, mode))
        if mode == "suite":
            m, = [s for s in memory if s["version"] == v and s["suite"] == "library-live"]
            check(all(r[k] == m[k] for k in m), "online memory table")
    print("Distinct raw trajectory logs in live tests", len({r["raw_sha"] for r in study.values()}))
    bins = table("live_windows", 109)
    live, = [r for r in sub if r["version"] == "180" and r["suite"] == "library-live"]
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

    heights = {r["test"]:r for r in table("heights", 16)}
    expected = {r["suite"]+"/"+r["run"] for r in rows} | {"repeat1/online-1","repeat4/online-4"}
    check(set(heights) == expected, "map height coverage")
    for t, r in heights.items():
        check(0 <= float(r["max_dt_s"]) <= 1e-5 and
              abs(float(r["vertical_map_m"]) - float(r["vertical_level_m"]) -
                  float(r["gravity_drift_m"])) < 1e-6, t)
    data = json.loads((E/"decomposition.json").read_text())
    check(data["keyframes"] == 3900 and data["max_dt_s"] == 0 and data["integrated_raw_peak_m"] < 1e-6
          and data["sampled_raw_peak_m"] < .01 and math.isclose(
              data["map_minus_raw_m"] + data["raw_minus_level_m"], data["map_dz_m"] - data["level_dz_m"])
          and math.isclose(data["projected_map_m"] - data["level_dz_m"], data["gravity_drift_m"]),
          "height decomposition")
    for k in ("native_peak_m","gravity_peak_m","gravity_drift_m"):
        check(math.isclose(data[k], float(heights["library/offline-4"][k]), abs_tol=1e-5), k)
    check(heights["library/offline-4"]["height_handoff"] == "review", "height handoff")
    timing = table("finish", 6)
    for v in ("179", "180"):
        group = [r for r in timing if r["version"] == v]
        check({(r["group"],r["test"]) for r in group} == {
              ("suite","library/offline-4"),("repeat","library/offline-4"),
              ("suite","library-live/online-4")}, "finish coverage")
        for r in group:
            stages = [float(r[k+"_s"]) for k in ("wide","fit","reproject","keyframe","cloud","saved")]
            check(stages == sorted(stages) and 0 < stages[0] <= stages[-1] < 1000 and
                  (r["library"] == lib) == (v == "180") and (r["runtime"] == run) == (v == "180"),
                  ("finish stages", r["test"]))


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

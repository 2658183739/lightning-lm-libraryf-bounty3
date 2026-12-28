"""Read-only completeness, provenance and consistency checks. This is not an acceptance test."""
import argparse
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

E = Path(__file__).resolve().parent / "evidence"
old = "167a1a464a9f9ad0a59d867e77304ca373c377879b0cc296d31bc78e0b6a7268"
retained = "b45b60147e5479f54fdf36027f6bd74d9b2a627f135b47e9ede01aefd9257007"
new = "6ff944ea8987725a142690f8d912692d4b9ead82ad298ef0db15616473c98c8b"
run = "e2de52bc4068683cd96e648147acdd52263f3691f03ad50ceaafc1c233d4b294"
lib = "25d4343066eccac50782380c7149d80fe04765844d3a25e07899519dcea79149"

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

def check_handoff():
    lock = {name: h for h, name in (s.split() for s in (E / "holdout.lock").read_text().splitlines())}
    check(lock["base.so"] == old and lock["fence.so"] == new, "holdout binaries")
    code = E.parent
    for name in ("holdout.sh", "translated.py", "pilot.py", "analysis.py", "map_store.py", "review_handoff.py"):
        roots = (code, code.parent, code.parents[1] / "v163/source/submission/libraryf/v175")
        f = next((p / name for p in roots if (p / name).is_file()), None)
        if f or name in ("map_store.py", "review_handoff.py"):
            check(f and digest(f) == lock[name], "holdout code " + name)
        check(len(lock[name]) == 64, name)
    panel_sizes = {"shift": 30, "extra": 12, "fresh": 16, "prefix": 6, "holdout": 16}
    expected = [(t, r) for t, n in panel_sizes.items() for r in table(t, n)]
    holdout = {f"{k}_early{t}" for k in ("imu2", "imu6", "lidar6", "drop6") for t in (12, 37, 59, 79)}
    check({r["test"] for t, r in expected if t == "holdout"} == holdout, "holdout names")
    check(not any(r["test"] in holdout for t, r in expected if t != "holdout"), "overlap")
    risk = table("handoff_risk", len(expected))
    for (t, src), out in zip(expected, risk):
        check(out["panel"] == t and all(out[k] == src[k] for k in ("test", "old_saved_max", "new_saved_max")), t)
        state = "no_export"
        if int(src["new_exported"]):
            arc, chord, gravity, missing, duration = [float(src["new_" + k])
                                                      for k in ("arc", "chord", "gravity", "missing", "duration")]
            if missing > max(3., .08 * duration):
                score = math.hypot(chord / (2. + .01 * arc), gravity / max(3., 1. + .01 * arc))
                check(math.isclose(score, float(out["fraction"]), rel_tol=1e-9), (t, out["test"], "motion"))
            else:
                check(out["fraction"] == "", out["test"])
            state = "hold" if float(out["fraction"] or 0) > 1 else "other_checks_required"
        check(state == out["status"], (t, out["test"]))
    shifted = [r for r in risk if r["panel"] != "prefix"]
    severe = [r for r in shifted if r["old_saved_max"] and float(r["old_saved_max"]) > 5.]
    check(len(shifted) == 74 and sum(int(r["old_exported"]) for t,r in expected if t != "prefix") == 72,
          "shifted baseline count")
    for group, counts in ((severe, [9, 1, 0]), (shifted, [20, 5, 49])):
        check([sum(r["status"] == s for r in group)
              for s in ("no_export", "hold", "other_checks_required")] == counts, "map outcomes")
    for panels in ({"shift", "extra", "fresh"}, {"holdout"}):
        rows = [r for r in risk if r["panel"] in panels]
        print("handoff", len(rows), "refused, held, require more checks",
              *[sum(r["status"] == s for r in rows) for s in ("no_export", "hold", "other_checks_required")])

def tests(screen):
    check(digest(E / "runtime.sha256") == run, "runtime")
    for r in table("consistency", 7):
        check(r["lib"] == new and all(float(r[k + "_delta"]) == 0 and int(r[k + "_n"]) > 0
                                       for k in ["front", "output", "saved"]), r["test"])
    windows = table("windows", 48)
    table("common", 48)
    table("shared", 12)
    imu = table("imu_segments", 3032)
    for case, blocks, observed, n in (("imu2",216,149,175), ("imu6",542,354,564)):
        for v in ("174","175"):
            w = [x for x in windows if x["case"] == case and x["stream"] == "raw" and
                 x["region"] == "missing" and x["run"].endswith("official" + v)]
            f = [x for x in imu if x["version"] == v and x["case"] == case and x["basis"] == "raw"]
            seen = [x for x in f if int(x["n"]) > 0]
            check(len(f) == blocks and len(seen) == observed and sum(int(x["n"]) for x in seen) == n, case)
            check(len(w) == 1 and int(w[0]["n"]) == n and
                  abs(max(float(x["peak_error"]) for x in seen) - float(w[0]["zmax"])) < 1e-6, (case, v))
            print(case, v, "z P50/max, max local increase", w[0]["z50"], w[0]["zmax"],
                  round(max(float(x["max_increment"]) for x in seen), 6))
    for t, n in (("shift", 30), ("prefix", 6), ("end175", 5), ("near175", 14), ("long175", 10),
                 ("extra", 12), ("fresh", 16), ("holdout", 16)):
        rows = table(t, n)
        check(len({(r["test"], r.get("control")) for r in rows}) == n, "duplicate " + t)
        for r in rows:
            check(r["new_lib"] == new and r["old_lib"] == (retained if t in {"shift", "prefix"} else old),
                  (t, r["test"], r["old_lib"], r["new_lib"]))
            check(len(r["sequence"]) == 64 and (len(r["mask"]) == 64 or r["test"] == "clean"), t)
            if not int(r["new_exported"]):
                check(r["new_reason"] and not r.get("new_saved_max"), (t, r["test"], "quarantine"))
        if t.endswith("175"):
            compare = {(r["test"], v, k) for r in rows for v in ("old", "new")
                       for k in ("raw", "trusted", "saved") if k != "saved" or int(r[v+"_exported"])}
            br = table("brackets-" + t, len(compare))
            check({(r["test"], r["side"], r["kind"]) for r in br} == compare and
                  all(float(r["max_span_s"] or "0") <= .220001 for r in br), "time alignment " + t)
            print(t, "recovery <= 5s", *[sum(0 <= float(r[v+"_recovery_s"] or -1) <= 5
                                             and int(r[v+"_resumed"]) for r in rows)
                                           for v in ("old", "new")], "/", n)
        else:
            bad = {r["test"] for r in rows if float(r["old_saved_max"] or 0) > 5}
            banned = {r["test"] for r in rows if not int(r["new_exported"])}
            print(t, "old peak >5m", len(bad), "blocked", len(banned & bad), "other blocks", sorted(banned-bad),
                  "exported peak", round(max(float(r["new_saved_max"] or 0) for r in rows), 4))
    for mode, reason in (("bare","implausible-motion"),("profile","gravity-disagreement")):
        x=json.loads((E/("reject_"+mode+".json")).read_text())
        check(x["mode"] == mode and x["library"] == lib and x["rejected"] and x["tmp_removed"]
              and not x["files"] and x["status"] == 1 and any(reason in v for v in x["events"]), mode)
        case=next(r for r in table("shift",30) if r["test"] == x["test"])
        check(case["mask"] == x["mask"] and int(case["new_exported"]) == 0, "translated mask")
    check_handoff()
    events = table("hold_events", 29)
    expected = {(panel, r["test"]): r["new_recovery_s"]
                for panel, n in (("end175", 5), ("near175", 14), ("long175", 10))
                for r in table(panel, n)}
    check({(r["panel"], r["test"]) for r in events} == set(expected), "hold events")
    for r in events:
        name = (r["panel"], r["test"])
        check(len(r["log_sha256"]) == 64 and
              r["gravity_between"] == r["gravity_before_resume"] == "0", name)
        ref = expected[name]
        check(bool(ref) == bool(r["resume_s"]) and (not ref or
              abs(float(r["resume_s"]) - float(ref)) <= .001), name)
        check(not r["first_gravity_s"] or (ref and float(r["first_gravity_s"]) >= float(ref) - .001),
              name)
    faults = table("displacement", 13)
    panels = {0: ("knocked0", [179,180,330,349,351]), 6.8: ("knocked6", [179,180,181]),
              24: ("knocked24", [121,180,330,349,351])}
    expect = {("long175", r["test"]) for r in table("long175", 10)}
    for gap, (panel, positions) in panels.items():
        group = [r for r in faults if float(r["seconds"]) == gap]
        check({r["test"] for r in group} == {"deep"+str(s) for s in positions}, panel)
        expect.update((panel, r["test"]) for r in group)
        for r in group:
            check(r["control_lib"] == new and r["diagnostic_lib"] ==
                  "72243826a30c0e0b32cc2bec2e0ef00bc7e9d0399c77e4d4c43402d48195dfc0", panel)
            check(r["early_gravity"] == r["early_incremental"] == "0" and
                  0 <= float(r["resume_s"]) <= float(r["first_incremental_s"])+.001 and
                  int(r["trusted_pair"]) > 0 and len(r["log_sha"]) == 64, (panel, r["test"]))
            check(0 <= float(r["yaw_first_deg"]) <= float(r["yaw_peak_deg"]) <= 180 and
                  bool(r["saved_peak"]) == (r["exported"] == "1"), r["test"])
    anchor = table("anchor", 69)
    check({(r["panel"],r["test"],int(r["prefix_s"])) for r in anchor} ==
          {(p,n,s) for p,n in expect for s in (20,40,60)}, "anchor inputs")
    for r in anchor:
        x,y,z = (float(r[k]) for k in ("first_vs_clean", "clean_first", "resumed_first"))
        check(0 < int(r["n"]) <= int(r["post"]) and int(r["calibration_n"]) >= 15 and
              abs(x-y) - 1e-6 <= z <= x+y+1e-6, (r["panel"],r["test"],"anchor"))
    if screen:
        return
    for t in ("serial", "parallel"):
        pairs = table(t + "-pairs", 12)
        check({p["test"] for p in pairs} == {"clean", "drop6", "imu6"}, t)
        for r in table(t, 3):
            group = [p for p in pairs if p["test"] == r["test"]]
            check(r["library_a"] == old and r["library_b"] == new and
                  int(r["ab_pairs"]) == int(r["ba_pairs"]) == 2, (t, r["test"]))
            check(len(group) == 4 and {(p["round"],p["order"]) for p in group} ==
                  {("1","AB"),("1","BA"),("2","AB"),("2","BA")} and
                  all(p["library_a"] == old and p["library_b"] == new for p in group) and
                  len({(p["mask"],p["sequence"]) for p in group}) == 1, (t, r["test"], "order"))
            for k in ("cpu_s", "wall_s", "peak_mib"):
                for side in ("a","b"):
                    mean = statistics.mean(float(p[k+"_"+side]) for p in group)
                    check(abs(mean - float(r[k+"_mean_"+side])) < 1e-6, (r["test"], k, side))
    rows = table("replays", 14)
    keys = {(r["suite"], r["run"]) for r in rows}
    check(len(keys) == 14, "duplicate replay")
    for r in rows:
        check(r["revision"] == "v1.75.0-rc2" and r["library"] == lib, r["run"])
        for sensor in ("lidar", "imu"):
            check(int(r[sensor+"_input"]) == int(r[sensor+"_worker"]) > 0, (sensor, r["run"]))
        check(int(r["overflow_events"]) == int(r["zero_matches"]) == 0, r["run"])
    maps = table("maps", 14)
    check({(r["suite"], r["run"]) for r in maps} == keys, "map coverage")
    for r in maps:
        check(int(r["tile_points"]) == int(r["global_points"]) > 0 and 0 <= float(r["iou25"]) <= 1,
              ("map", r["run"]))
    sub = table("subscribers", 10)
    for v in ("174", "175"):
        qr = [r for r in sub if r["version"] == v]
        check(len(qr) == 5, v)
        for r in qr:
            check(int(r["delivered"]) == int(r["logged"]) > 0 and all(int(r[k]) == 0 for k in
                  ("missing", "extra", "invalid", "nonpositive_sensor", "nonpositive_monotonic", "nonpositive_logged")),
                  ("subscriber", r["run"], v))
            if v == "175":
                check(r["runtime"] == run and r["library"] == lib, "subscriber build")
        print(v, "poses", sum(int(r["delivered"]) for r in qr), "max ms", max(float(r["monotonic_max_ms"]) for r in qr))
    expected_live = {("workstation","online-1"), ("workstation","online-4"),
                     ("library-live","online-4"), ("repeat1","online-1"), ("repeat4","online-4")}
    check({(r["suite"],r["run"]) for r in sub if r["version"]=="175"} == expected_live,
          "live coverage")
    for t, n in (("workstation",5),("single",7),("library",1),("library-live",1),("repeat1",1),("repeat4",1)):
        q = json.loads((E/(t+".json")).read_text(encoding="utf8"))
        check(len(q["rows"]) == n, t)
        if t in ("repeat1","repeat4"):
            # Online-only repeats have no suite-wide check. Match the per-run
            # manifest from the subscriber and the corresponding primary run.
            row = q["rows"][0]
            live, = [s for s in sub if s["version"] == "175" and s["suite"] == t]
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
    bins = table("live_windows", 109)
    live, = [r for r in sub if r["version"] == "175" and r["suite"] == "library-live"]
    main = [int(b["arrival_count"]) for b in bins]
    check([int(b["start_s"]) for b in bins] == list(range(10, 1100, 10)) and
          len(main) == int(live["interior_10s"]) and 0 < min(main) == int(live["min_per_10s"]) and
          max(main) == int(live["max_per_10s"]), "subscriber windows")
    check([(b["start_s"], b["arrival_count"]) for b in bins if int(b["kit_wall_count"]) == 0] ==
          [("1090", "50")] and "empty_window" in live["flags"], "kit wall window")
    table("localize", 3)
    table("stair", 3)
    q = json.loads((E/"handoff.json").read_text(encoding="utf8"))
    check(len(q) == 9 and q[-1]["actual"] == q[0]["actual"] != q[1]["actual"] and
          sum(bool(r["rejection"]) for r in q) == 2, "rollback")
    print("Evidence checks complete. Review flags remain independent.")

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--screen", action="store_true")
    p.add_argument("--hashes", action="store_true")
    cfg = p.parse_args()
    if cfg.hashes:
        for line in (E.parent/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
            h, name = line.split("  ", 1)
            check(digest(E.parent/name) == h, name)
    tests(cfg.screen)

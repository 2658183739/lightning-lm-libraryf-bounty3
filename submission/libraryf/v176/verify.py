"""Read-only completeness, provenance and consistency checks. This is not an acceptance test."""
import argparse
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

E = Path(__file__).resolve().parent / "evidence"
old = "6ff944ea8987725a142690f8d912692d4b9ead82ad298ef0db15616473c98c8b"
new = "6042ecb2c017a593c51bf9df59347e33f3ead6531485384ea66fbdfa343fb4df"
run = "707fb22c1f7e90d295a1c5c4094061cc06b8d2e6b21f2b09dadd6df62142044d"
lib = "067e9e474123332c163251936eebaabe89c20aa646fa87063949eb81323374f2"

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
    check(len(seen) == 293, "runtime coverage")
    print("Source matches", run)

def check_pilots():
    panels = {"gate":7, "long":10, "end":5, "near":14, "shift":30, "extra":12, "fresh":16, "holdout":16}
    paired = table("paired", sum(panels.values()))
    check(len({(r["panel"], r["test"]) for r in paired}) == len(paired), "duplicate input")
    for panel, n in panels.items():
        group = [r for r in paired if r["panel"] == panel]
        check(len(group) == n, panel)
        for r in group:
            check(r["old_library"] == old and r["new_library"] == new, (panel, r["test"]))
            for side in ("old_", "new_"):
                check(int(r[side+"frames"]) > 0 and r[side+"exported"] in ("0", "1"), panel)
                check(bool(r[side+"blocked"]) == (r[side+"exported"] == "0"), (panel,r["test"],side))
            if panel == "gate":
                check(all(r[k+"_equal"] == "1" for k in ("raw", "level", "saved")), r["test"])
    leak, = [r for r in paired if r["test"] == "lidar6_early49" and r["panel"] == "fresh"]
    check(leak["old_exported"] == "1" and float(leak["old_saved_max"]) > 4 and
          "tilt-and-deformation" in leak["new_blocked"], "translated lidar probe")
    with (E / "post_gap.csv").open(encoding="utf8", newline="") as f:
        post = list(csv.DictReader(f))
    expected = set()
    for r in paired:
        if r["panel"] in {"long", "end", "near"}:
            for side in ("old", "new"):
                for out in ("front", "trusted", "level_vs_map", "saved"):
                    if out == "saved" and r[side+"_exported"] == "0":
                        continue
                    for method in ("exact", "interpolated"):
                        expected.add((r["panel"],r["test"],side,out,method))
    key = lambda r: tuple(r[k] for k in ("panel","test","version","output","method"))
    check(len(post) == len(expected) and {key(r) for r in post} == expected, "post-gap coverage")
    for r in post:
        check(0 <= int(r["n"]) <= int(r["post"]) and bool(r["peak"]) == (int(r["n"]) > 0), key(r))
        if r["panel"] != "long" or r["version"] != "new" or r["output"] != "trusted" or r["method"] != "interpolated":
            continue
        before, = [a for a in post if key(a) == ("long", r["test"], "old", "trusted", "interpolated")]
        check(r["witness"] == "1" and r["wait"] == before["wait"] and r["n"] == before["n"] and
              float(r["z_peak"]) < float(before["z_peak"]), r["test"])
    outside = table("challenge", 12)
    check(len({r["mask"] for r in outside}) == 12 and
          not ({r["mask"] for r in outside} & {r["mask"] for r in paired}), "reused additional input")
    check({r["test"] for r in outside} == {s+"_early"+str(t) for s in ("imu6","lidar6","drop6")
          for t in (5,30,60,88)}, "additional shifts")
    for r in outside:
        check(r["old_library"] == old and r["new_library"] == new, r["test"])
        for side in ("old_", "new_"):
            check(int(r[side+"frames"]) > 0 and bool(r[side+"blocked"]) == (r[side+"exported"] == "0"),
                  (side,r["test"]))
    anchor = table("anchor", 99)
    check(all(int(r["n"]) > 0 for r in anchor) and
          all(sum(r["prefix_s"] == str(s) for r in anchor) == 33 for s in (20,40,60)), "prefix calibration")
    base_lib = "25d4343066eccac50782380c7149d80fe04765844d3a25e07899519dcea79149"
    for end, n in ((180,26),(349,25)):
        row, = [x for x in paired if x["panel"] == "long" and x["test"] == "loss"+str(end)]
        for v, side, library in ((175,"old_",base_lib), (176,"new_",lib)):
            label = f"probe-{v}-{end}"
            p = json.loads((E/(label+".json")).read_text(encoding="utf8"))
            check(p["library"] == library and p["test"] == row["test"] and p["mask"] == row["mask"], label)
            check(p["trusted"] == int(row[side+"trusted"]) and p["wait"] == float(row[side+"wait"]) and
                  p["witness"] == int(v == 176) and p["tmp_removed"], label)
            check(p["blocked"] == (end == 180) == (p["status"] != 0) == (p["files"] == 0)
                  and p["has_cloud"] == (end == 349), label)
            pts = p["post"]
            check(len(pts) == n and all(len(q) == 12 and all(map(math.isfinite,q)) for q in pts) and
                  pts[0][0] >= p["hold"]+p["wait"]-.001 and
                  all(b[0] > a[0] for a,b in zip(pts, pts[1:])), label)
            if v == 175:
                prior = p
            else:
                check(all(prior[k] == p[k] for k in ("counts","bag","config","hold","wait","trusted")), label)
                check([x[0] for x in prior["post"]] == [x[0] for x in pts], label)
    screens = table("screens", 71)
    check(screens[0]["library"] == old and len({r["run"] for r in screens}) == 71, "screen")
    for p in table("displacement", 13):
        check(p["control_lib"] == new and p["diagnostic_lib"] != new and
              int(p["early_gravity"]) == int(p["early_incremental"]) == 0, p["test"])
    for mode in ("bare", "profile", "tilt"):
        r = json.loads((E/("reject_"+mode+".json")).read_text(encoding="utf8"))
        check(r["mode"] == mode and r["status"] == 1 and r["rejected"] and r["tmp_removed"]
              and not r["files"] and r["library"] == lib, mode)

    return paired, outside


def check_diagnostics(paired, outside):
    events = table("hold_events", 29)
    check(sum(bool(r["resume_s"]) for r in events) == 27 and
          all(int(r["gravity_between"]) == 0 and int(r["gravity_before_resume"]) == 0
              for r in events), "unconfirmed gravity output")
    with (E / "post_gap.csv").open(encoding="utf8", newline="") as f:
        group = [r for r in csv.DictReader(f) if r["panel"] == "long" and
                 r["output"] == "trusted" and r["method"] == "interpolated"]
    x, y = [{r["test"]: r for r in group if r["version"] == v} for v in ("old", "new")]
    check(len(x) == 10 and x.keys() == y.keys() and len(group) == 20, "long gaps")
    for k in x:
        check(x[k]["wait"] == y[k]["wait"] and y[k]["witness"] == "1" and
              int(y[k]["n"]) > 0 and float(y[k]["z_peak"]) < float(x[k]["z_peak"]), k)
    worse = sorted(k for k in x if float(y[k]["peak"]) > float(x[k]["peak"]))
    check(worse == ["loss330", "loss349", "loss351"], "3D regression list")
    for key in ("peak", "z_peak", "xy_peak", "wait"):
        print("Long gaps, worst", key, *(round(max(float(r[key]) for r in s.values()), 5) for s in (x, y)))
    risk = table("handoff_risk", 74)
    for side, expected in (("old", [20, 5, 49]), ("new", [21, 5, 48])):
        counts = [sum(r[side + "_action"] == s for r in risk)
                  for s in ("no_export", "hold", "other_checks_required")]
        check(counts == expected, side + " isolation")
    check([r["test"] for r in risk if r["new_action"] != r["old_action"]] == ["lidar6_early49"],
          "changed map decisions")
    remaining = [r for r in risk if r["new_action"] == "other_checks_required"]
    print("Worst map still requiring review", max((float(r["new_saved_max"]), r["test"]) for r in remaining))
    routes = table("route", 93)
    sources = {(r["panel"], r["test"]): r for r in paired + outside
               if r["panel"] in ("gate", "shift", "extra", "fresh", "holdout", "unseen-m2")}
    check(len(sources) == len(routes) and
          set(sources) == {(r["panel"], r["test"]) for r in routes}, "route coverage")
    for row in routes:
        r = sources[row["panel"], row["test"]]
        if r["new_exported"] == "0":
            check(row["previous"] == row["decision"] == "no_export" and
                  int(row["matches"]) == 0 and not row["maximum"], "unavailable route")
            continue
        before = "hold" if float(r["new_fraction"] or 0) > 1. else "other_checks_required"
        counts = json.loads(row["quarters"])
        peak = float(row["maximum"])
        check(len(counts) == 4 and all(type(c) is int and c >= 0 for c in counts)
              and sum(counts) == int(row["matches"]) == int(r["new_saved_n"])
              and abs(peak - float(r["new_saved_max"])) < 1.e-5, ("route metrics", row))
        flag = ("disagreement" if peak > 2. else
                "insufficient" if not all(counts) or sum(counts) < 12 else "no_alert")
        check(row["decision"] == flag and row["previous"] == before, ("route decision", row))
    for panel, expected in (("gate", [0, 2, 5]), ("unseen-m2", [7, 0, 1]), ("earlier", [21, 6, 21])):
        part = [r for r in routes if r["previous"] == "other_checks_required" and
                (r["panel"] if r["panel"] in ("gate", "unseen-m2") else "earlier") == panel]
        check([sum(r["decision"] == k for r in part) for k in
               ("disagreement", "insufficient", "no_alert")] == expected, ("route decisions", panel))
    points = table("imu_points", 739)
    motion = table("motion", 12)
    check({(r["case"], r["target"]) for r in motion} ==
          {(case, endpoint) for case in ("imu2", "imu6", "lidar2", "lidar6", "drop2", "drop6")
           for endpoint in ("peak", "last")}, "motion coverage")
    for r in motion:
        angle = float(r["attitude_z"])
        check(abs(angle - (float(r["left_z"]) + float(r["right_z"])) / 2.) < 1e-10 and
              abs(float(r["initial_z"]) + angle + float(r["remaining_z"]) -
                  float(r["signed_z"])) < 1e-10, ("motion split", r["case"], r["target"]))
        if r["case"] == "imu6" and r["target"] == "peak":
            peak = max((p for p in points if p["case"] == "imu6"), key=lambda p: abs(float(p["signed_z"])))
            check(abs(float(peak["signed_z"]) - float(r["signed_z"])) < 1e-9 and
                  int(r["over_510ms"]) == 0, "IMU peak alignment")
    for case, total, valid, above, prior in (("imu2", 175, 171, 73, 73), ("imu6", 564, 545, 295, 290)):
        rows = [r for r in points if r["case"] == case]
        known = [r for r in rows if r["before_z"]]
        check(len(rows) == total and len(known) == valid, case + " denominators")
        check(all(bool(r["before_z"]) == bool(r["delta_z"]) == bool(r["lead_s"] and
                  0 <= float(r["lead_s"]) <= .25) for r in rows), case + " predecessor")
        check(all(abs(float(r["before_z"]) + float(r["delta_z"]) - float(r["signed_z"])) < 1e-10
                  for r in known), case + " decomposition")
        large = [r for r in known if abs(float(r["signed_z"])) > .3]
        check(len(large) == above and sum(abs(float(r["before_z"])) > .3 for r in large) == prior,
              case + " inherited error count")
        z = [abs(float(r["signed_z"])) for r in rows]
        m, = [r for r in table("windows", 48) if r["run"] == "official176" and
              r["case"] == case and r["region"] == "missing" and r["stream"] == "raw"]
        check(abs(statistics.median(z) - float(m["z50"])) < 1e-6 and
              abs(max(z) - float(m["zmax"])) < 1e-6, case + " raw error")
        print(case, "already above 30 cm", prior, "/", above, "valid", valid, "/", total)


def tests():
    paired, outside = check_pilots()
    check_diagnostics(paired, outside)
    table("common", 48)
    table("shared", 12)
    windows = table("windows", 48)
    for sensor, n in (("imu2", 175), ("imu6", 564)):
        g = [r for r in windows if r["case"] == sensor and r["stream"] == "raw" and r["region"] == "missing"]
        check(len(g) == 2 and all(int(r["n"]) == n for r in g) and
              {k:v for k,v in g[0].items() if k != "run"} == {k:v for k,v in g[1].items() if k != "run"}, sensor)
    for t in ("serial", "parallel", "serial-quiet"):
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
        check(r["revision"] == "v1.76.0-rc1" and r["library"] == lib, r["run"])
        for sensor in ("lidar", "imu"):
            check(int(r[sensor+"_input"]) == int(r[sensor+"_worker"]) > 0, (sensor, r["run"]))
        check(int(r["overflow_events"]) == int(r["zero_matches"]) == 0, r["run"])
    maps = table("maps", 14)
    check({(r["suite"], r["run"]) for r in maps} == keys, "map coverage")
    for r in maps:
        check(int(r["tile_points"]) == int(r["global_points"]) > 0 and 0 <= float(r["iou25"]) <= 1,
              ("map", r["run"]))
    sub = table("subscribers", 10)
    for v in ("175", "176"):
        qr = [r for r in sub if r["version"] == v]
        check(len(qr) == 5, v)
        for r in qr:
            check(int(r["delivered"]) == int(r["logged"]) > 0 and all(int(r[k]) == 0 for k in
                  ("missing", "extra", "invalid", "nonpositive_sensor", "nonpositive_monotonic", "nonpositive_logged")),
                  ("subscriber", r["run"], v))
            if v == "176":
                check(r["runtime"] == run and r["library"] == lib, "subscriber build")
        print(v, "poses", sum(int(r["delivered"]) for r in qr), "max ms", max(float(r["monotonic_max_ms"]) for r in qr))
    expected_live = {("workstation","online-1"), ("workstation","online-4"),
                     ("library-live","online-4"), ("repeat1","online-1"), ("repeat4","online-4")}
    check({(r["suite"],r["run"]) for r in sub if r["version"]=="176"} == expected_live,
          "live coverage")
    for t, n in (("workstation",5),("single",7),("library",1),("library-live",1),("repeat1",1),("repeat4",1)):
        q = json.loads((E/(t+".json")).read_text(encoding="utf8"))
        check(len(q["rows"]) == n, t)
        if t in ("repeat1","repeat4"):
            # Online-only repeats have no suite-wide check. Match the per-run
            # manifest from the subscriber and the corresponding primary run.
            row = q["rows"][0]
            live, = [s for s in sub if s["version"] == "176" and s["suite"] == t]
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
    live, = [r for r in sub if r["version"] == "176" and r["suite"] == "library-live"]
    main = [int(b["arrival_count"]) for b in bins]
    check([int(b["start_s"]) for b in bins] == list(range(10, 1100, 10)) and
          len(main) == int(live["interior_10s"]) and 0 < min(main) == int(live["min_per_10s"]) and
          max(main) == int(live["max_per_10s"]), "subscriber windows")
    print("Empty kit windows", [b["start_s"] for b in bins if int(b["kit_wall_count"]) == 0])
    table("localize", 3)
    table("stair", 3)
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

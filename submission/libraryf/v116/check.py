"""Validate the archived v1.16 regression evidence. No ROS dependencies."""
from pathlib import Path
import hashlib
import json
import statistics

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def require(condition, label):
    if not condition:
        raise SystemExit("Evidence check failed: " + label)


def read(name):
    return json.loads((HERE / "evidence" / (name + ".json")).read_text(encoding="utf8"))


def sha(data):
    return hashlib.sha256(data).hexdigest()


def main():
    manifest = json.loads((HERE / "manifest.json").read_text(encoding="utf8"))
    for name, digest in manifest.items():
        require(sha((ROOT / name).read_bytes().replace(b"\r\n", b"\n")) == digest, name)
    print("Verified %d text files (LF normalized)" % len(manifest))
    runs = read("zfinal")
    walls = read("wall-log")
    require(len({walls[k]["yaml"] for k in runs}) == 1, "offline config")
    for k, v in runs.items():
        require(sha(json.dumps(v["files"], sort_keys=True).encode()) == v["map_digest"], k)
        require((v["lidar"], v["imu"], v["errors"]) == (11098, 213167, 0), k)
        print("%-6s %3ds  CPU %.2fs  RSS %.2f MiB  %d regular updates" %
              (k, v["wall_s"], v["cpu_s"], v["rss_mib"], v["updates"]))
    for key in ("files", "extras", "map_digest", "time_digest", "updates", "graph_kf"):
        require(runs["z2"][key] == runs["old3"][key], "LibraryF " + key)
    require(walls["z2"]["supported_late"] == 191, "late scans")
    for k in ("z2", "zoffice", "zfront", "zrear"):
        require(not walls[k]["startup_and_walls"], k)
    require(sum("Wall tracking active" in e for e in walls["znew"]["startup_and_walls"]) == 5, "mixed events")
    road = read("zfinal-roads")["scores"]
    require(road["z2"]["fixed"] == road["old3"]["fixed"], "fixed windows")
    corridor = read("zcorridor")
    for c in "ABCDEFGHI":
        require(corridor["z" + c]["files"] == corridor["o" + c]["files"], c)
    for scope in ("graph", "full"):
        plain = read(scope + "-zcorridor")
        mixed = read(scope + "-blind-z")
        room = read(scope + "-rooms-z")
        for c in "ABCDEFGHI":
            require(plain["z" + c]["rmse_m"] < plain["p" + c]["rmse_m"], scope + c)
        print(scope, "A-I mean, rooms, J/K/L cm; order: candidate then PR fine")
        for a, b in (("z", "znew"), ("p", "xfine")):
            scores = [statistics.mean(plain[a + c]["rmse_m"] for c in "ABCDEFGHI"),
                      room[b]["rmse_m"]] + [mixed[a + c]["rmse_m"] for c in "JKL"]
            print(" ".join("%.2f" % (100 * v) for v in scores))
    traces = read("transport-check")
    online = {}
    for key in ("cross", "p-online", "z-online", "repeat", "repeat-pr", "recheck"):
        online.update(read(key)["runs"])
    print("name status accepted paired bad overflow max_gap_ms changes peak_MiB")
    names = "oref om1 nfinal nload nmax nrepeat pref3 pref4 pm3 pm4 ppeak2 pmax rechecknew recheckpr".split()
    for field in ("yaml", "map"):
        require(len({traces[k][field] for k in names}) == 1, "online " + field)
    for k in names:
        v, meta = online[k], traces[k]
        t = v["transport"]
        require(v["status"] == meta["status"], k)
        if k.startswith("n") or k == "rechecknew":
            require((v["lidar"], v["imu"], v["errors"], v["failures"]) == (452, 8301, 0, []), k)
            require(t["bad"] == v["details"]["overflow_events"] == meta["n_rejections_after_init"] == 0, k)
            require(v["status"] == "REVIEW" and meta["n_rejections_before_init"] == 23, k)
        print(k, v["status"], v["accepted"], t["paired"], t["bad"], v["details"]["overflow_events"],
              round(t["max_wall_gap_s"] * 1000, 2), len(v["budget_transitions"]), round(meta["rss_mib"], 2))
    early = read("npeak")
    require(early["status"] == "FAIL" and early["imu"] == 8300, "early negative control")
    print("Earlier npeak:", early["status"], early["failures"])
    for mode in ("slam", "loc"):
        v = read("office5-" + mode)
        require(v["status"] == "REVIEW" and not v["failures"], "5 Hz " + mode)
        print("Office 5 Hz", mode, v["status"], v["review"])
    print("Evidence consistent. This is not robot acceptance or a new replay.")


if __name__ == "__main__":
    main()

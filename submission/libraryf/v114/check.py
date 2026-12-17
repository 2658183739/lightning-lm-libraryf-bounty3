"""Validate the recorded comparison with Python 3.8+ and no ROS installation."""
import hashlib
import json
import statistics
from pathlib import Path

V = Path(__file__).resolve().parent
RESULTS = V / "results"


def require(condition, name):
    if not condition:
        raise ValueError("inconsistent evidence: " + name)


def read(name):
    return json.loads((RESULTS / (name + ".json")).read_text(encoding="utf8"))


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    tested = (RESULTS / "tested.sha256").read_text().splitlines()
    require(len(tested) == 14, "tested files")
    for line in tested:
        expected, path = line.split("  ", 1)
        require(digest((V.parents[2] / path).read_bytes().replace(b"\r\n", b"\n")) == expected, path)
    plan = digest((V / "pairs.json").read_bytes())
    require(plan == "eb7f9450c02fdff99a135e5bed46d3f7f130f892fbe17bd50f7165ccb5e87d75", "frozen plan")
    scores = {}
    for name in ("full", "finalscore", "prscores", "check2", "sweep"):
        result = read(name)
        require(result["plan_sha256"] == plan, name)
        for key, value in result["scores"].items():
            require(key not in scores or scores[key] == value, name + "/" + key)
            scores[key] = value
    runs = {**read("stage1"), **read("final")}
    reference = runs["a1"]
    require(len(reference["files"]) == 17 and len(reference["extras"]) == 2, "map file count")
    late = dict(line.split() for line in (RESULTS / "late.txt").read_text().splitlines())
    for group, count in (("a", 10), ("n", 10), ("p", 5), ("m", 3)):
        rss, cpu, hashes = [], [], set()
        for i in range(1, count + 1):
            name = group + str(i)
            r = runs[name]
            require([r[k] for k in ("lidar", "imu", "graph_kf", "errors", "warnings")]
                    == [11098, 213167, 718, 0, 0], name + " counts")
            h = digest(json.dumps(r["files"], sort_keys=True).encode())
            require(h == r["map_digest"], name + " map manifest")
            hashes.add(h)
            rss.append(r["rss_mib"])
            cpu.append(r["cpu_s"])
            score = scores[name]
            require(len(score["pairs"]) == 25, name + " pairs")
            if group in ("a", "n"):
                require(all(r[k] == reference[k] for k in ("files", "extras", "time_digest")), name)
                require(score == scores["a1"] and score["native"]["used"] == 15
                        and score["fixed"]["used"] == 16, name + " roads")
                if group == "n":
                    require(late[name] == "191", name + " late")
            else:
                require(score["native"]["used"] == 0, name + " overlap")
        print(f"{group} n={count} distinct_maps={len(hashes)} CPU median={statistics.median(cpu):.2f}s "
              f"RSS MiB min/median/sigma/max={min(rss):.2f}/{statistics.median(rss):.2f}/"
              f"{statistics.pstdev(rss):.2f}/{max(rss):.2f}")
    for case in ("solo2x1", "solo2x2", "final1x", "default1x", "final2x"):
        loc = read(case + "-loc")
        require(read(case + "-slam")["status"] == "CLEAN", case + " SLAM")
        expected = ("FAIL", 187, 7848) if case == "final2x" else ("REVIEW", 0, 8024)
        require((loc["status"], loc["details"]["queue_drops_logged"], loc["transport"]["paired"])
                == expected, case + " loc")
    arm = (RESULTS / "arm2.log").read_text()
    require(arm.count("relocatable, ARM aarch64") == 8 and "QEMU preview budget passed" in arm, "arm")
    for name in ("syn", "synthetic-graph"):
        data = read(name)
        print(name, "RMSE m", {k: round(data[k]["rmse_m"], 4) for k in ("cr1", "crp1", "hcn1", "hcp1")})
    print("Recorded results consistent. This is not a replay, board test or accuracy certificate.")


if __name__ == "__main__":
    main()

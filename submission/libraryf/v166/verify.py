"""Recompute branch summary from the per-run exports, without a ROS install."""
import csv
from pathlib import Path
from statistics import mean


def rows(name, count):
    with Path(__file__).with_name(name + ".csv").open(encoding="utf-8", newline="") as f:
        result = [r for r in csv.DictReader(f) if r.get("mode", "frozen") == "frozen"]
    if len(result) != count or len({(r["test"], r.get("event")) for r in result}) != count:
        raise ValueError(f"Unexpected or duplicate rows in {name}")
    return result


def main():
    drift = rows("drift", 56)
    windows = rows("windows65", 65)
    tails = rows("after", 65)
    jitter = rows("jitter", 5)
    if any(r["paired"] != "True" or r["before_exit"] != "0" or r["after_exit"] != "0"
           for r in jitter):
        raise ValueError("Unmatched or incomplete shifted replay")
    for key in ("before", "after"):
        print(key)
        for metric in ("d3", "xy", "z"):
            print(metric, round(mean(float(r[key + "_" + metric]) for r in drift), 4))
        print("stable", sum(r[key + "_stable"] == "True" for r in windows))
        for name, data in (("window", windows), ("tail", tails)):
            print(name, sum(float(r[key + "_peak"]) <= 1 for r in data), "of", len(data))
    for name, data in (("fixed", drift), ("shifted", jitter)):
        delta = [float(r["after_d3"]) - float(r["before_d3"]) for r in data]
        print(name, "better/equal/worse", sum(v < -1e-6 for v in delta),
              sum(abs(v) <= 1e-6 for v in delta), sum(v > 1e-6 for v in delta))
    worst = max(jitter, key=lambda r: float(r["after_peak"]))
    print("shifted worst", worst["test"], worst["before_peak"], worst["after_peak"])


if __name__ == "__main__":
    main()

"""Print comparisons for the common geometry and height metrics, including losses."""
import argparse
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(work):
    prev = HERE.parent / "v15"
    refs = (read(HERE.parent / "v14/joint.json")["runs"]["pr6"],
            read(prev / "ref15.json")["runs"]["ref15"],
            read(work / "ref16.json")["runs"]["ref16"])
    for key in ("native", "raw"):
        wall = [v[key] for v in refs]
        for metric in ("max_angle_deviation_deg", "corner_max_deg",
                       "corner_rms_deg", "longest_over_shortest_side"):
            yield key + "/" + metric, [v[metric] for v in wall]
        for side in ("north", "south", "west", "east"):
            yield f"{key}/{side}_rms_cm", [v["walls"][side]["in_sample_rms_m"] * 100 for v in wall]
    past = read(prev / "ref15-win.json")
    now = read(work / "ref16-win.json")
    for dt in ("pooled", "shifted", *[k for k in now if "support" in now[k]]):
        for kind in ("all", "low"):
            values = [now[dt][kind]["pr6"], past[dt][kind]["ref15"], now[dt][kind]["ref16"]]
            if len({(x["pairs"], x["cells"]) for x in values}) != 1:
                raise ValueError("Unpaired observations at " + dt)
            for metric in ("p50_m", "p90_m", "p95_m", "median_pair_p90_m", "over_0p20_m"):
                if metric == "over_0p20_m":
                    yield f"{dt}/{kind}/over_20cm_count", [x[metric] for x in values]
                else:
                    yield f"{dt}/{kind}/{metric[:-2]}_cm", [x[metric] * 100 for x in values]


def report(work):
    print("| Metric | PR #6 | v1.5 | v1.6 | vs PR #6 | vs v1.5 |")
    print("|---|---:|---:|---:|---|---|")
    for metric, values in rows(work):
        if not all(math.isfinite(x) and x >= 0 for x in values):
            raise ValueError("Invalid metric " + metric)
        flags = ["lower" if values[2] < x else "higher" if values[2] > x else "equal"
                 for x in values[:2]]
        scores = [f"{x:.5f}" if isinstance(x, float) else str(x) for x in values]
        print("| " + " | ".join([metric, *scores, *flags]) + " |")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path, nargs="?", default=HERE)
    report(parser.parse_args().work)

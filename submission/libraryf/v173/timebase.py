#!/usr/bin/env python3
"""Cross-check wall clock reversals against independent pose arrival stamps."""
import csv
import gzip
import sys
from pathlib import Path
from timing import stamp


def audit(directory):
    with gzip.open(directory / "observations.csv.gz", "rt") as src:
        obs = list(csv.DictReader(src))
    samples = []
    with gzip.open(directory / "details.gz", "rt", errors="replace") as src:
        day = 0
        for line in src:
            if 'Gravity odometry ' not in line:
                continue
            wall = stamp(line)
            if samples and wall + day < samples[-1][0] - 43200:
                day += 86400
            samples.append((wall + day, round(float(line.split("Gravity odometry ")[1].split()[0])*1e9)))
    if len(samples) != len(obs) or len(obs) < 2:
        raise ValueError("No complete paired live stream for " + str(directory))
    skew = [abs(s-int(o["sensor_ns"])) for (_,s),o in zip(samples,obs)]
    if max(skew) > 2000:
        raise ValueError("Timestamp pairing outside 2 us tolerance")
    host = [int(o["host_ns"]) for o in obs]
    sensor = [int(o["sensor_ns"]) for o in obs]
    wall = [w for w,_ in samples]
    changes = [i for i in range(1,len(wall)) if wall[i] <= wall[i-1]]
    def gap(values,i):
        return values[i]-values[i-1]
    def peak_ms(values):
        return round(max(gap(values,i) for i in changes)/1e6,3) if changes else ""
    return dict(suite=directory.parent.name, run=directory.name, paired=len(obs),
                max_pair_delta_ns=max(skew), wall_span_s=round(wall[-1]-wall[0],6),
                host_span_s=round((host[-1]-host[0])/1e9,6),
                sensor_span_s=round((sensor[-1]-sensor[0])/1e9,6),
                wall_nonpositive=len(changes),
                min_wall_dt_ms=round(min(gap(wall,i) for i in range(1,len(wall)))*1000,3),
                same_index_host_nonpositive=sum(gap(host,i)<=0 for i in changes),
                same_index_sensor_nonpositive=sum(gap(sensor,i)<=0 for i in changes),
                same_index_max_host_ms=peak_ms(host), same_index_max_sensor_ms=peak_ms(sensor))


if __name__ == "__main__":
    paths = sorted(Path(sys.argv[1]).glob("*/online-*/observations.csv.gz"))
    data = [audit(path.parent) for path in paths]
    if not data:
        raise SystemExit("No online observations found")
    writer = csv.DictWriter(sys.stdout,fieldnames=list(data[0]),lineterminator="\n")
    writer.writeheader()
    writer.writerows(data)

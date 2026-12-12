"""Record process measurements and input gaps for a local M20 db3 replay."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import sqlite3
import struct

import numpy as np


def collect(run):
    log, = (run / "log").glob("lightning-*/details.*")
    text = log.read_text(errors="replace")
    peak, = re.findall(r"Maximum resident set size \(kbytes\):\s*(\d+)",
                       (run / "timing.txt").read_text())
    counts = re.findall(r"Input thinning phase=(\d+) kept=(\d+) seen=(\d+)", text)
    return dict(peak_rss_kib=int(peak), exit=int((run / "exit-code.txt").read_text()),
                config_sha256=hashlib.sha256((run / "m20_pro.yaml").read_bytes()).hexdigest(),
                input_phase_kept_seen=[list(map(int, item)) for item in counts],
                bridged_s=[float(v) for v in re.findall(r"Bridging bounded IMU gap: ([.\d]+)", text)],
                abnormal_dt=text.count("get abnormal dt:"))


def intervals(db):
    conn = sqlite3.connect(db.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    try:
        sql = """SELECT substr(m.data,5,8) FROM messages m JOIN topics t ON t.id=m.topic_id
                 WHERE t.name='/IMU' ORDER BY m.timestamp,m.id"""
        times = np.array([sec * 10**9 + ns for (data,) in conn.execute(sql)
                          for sec, ns in [struct.unpack("<iI", data)]], dtype=np.int64)
    finally:
        conn.close()
    delta = np.diff(times)
    return dict(samples=len(times), median_dt_ns=int(np.median(delta)),
                max_dt_ns=int(delta.max()), gaps_over_100ms=int((delta > 10**8).sum()))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("db", type=Path)
    p.add_argument("runs", type=Path, nargs="+")
    args = p.parse_args()
    report = dict(imu=intervals(args.db), runs={r.name: collect(r) for r in args.runs})
    Path("replay-info.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

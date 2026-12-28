"""Offline check of pre/post-gap apparent vertical. No clean poses or map needed.
The accelerometer includes linear acceleration. A large angle is a warning only.
"""
import csv
import math
from pathlib import Path
import sqlite3
import sys
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from loss130 import poses
from audit_writes import records


def accelerometer(bag):
    db = sqlite3.connect(bag.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)
    topic, = db.execute("select id from topics where type='sensor_msgs/msg/Imu'").fetchall()
    data = []
    for (payload,) in db.execute("select data from messages where topic_id=? order by id", topic):
        m = deserialize_message(payload, Imu)
        a = m.linear_acceleration
        data.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, a.x, a.y, a.z])
    db.close()
    return np.array(data)


def estimate(raw, imu, start, end):
    window = raw[(raw[:,0]>=start-1e-5)&(raw[:,0]<=end+1e-5)]
    if len(window)<3 or np.max(np.diff(window[:,0]))>.45:
        return
    a = imu[(imu[:,0]>=window[0,0])&(imu[:,0]<=window[-1,0])]
    if len(a)<60 or np.max(np.diff(a[:,0]))>.05:
        return
    direction = Slerp(window[:,0],Rotation.from_quat(window[:,4:8]))(a[:,0]).apply(a[:,1:]).mean(0)
    norm = np.linalg.norm(direction)
    if norm<1e-6:
        return
    return direction/norm


def analyze(path, imu):
    od, lines = poses(path)
    od = np.array(od)
    t = records(lines,"GapPrior")[0][0]
    prev = od[od[:,0]<t-1e-5][-1,0]
    before = estimate(od, imu, prev-2, prev)
    if before is None:
        return {}
    out = {}
    for secs in (.6,1.,2.,4.):
        after = estimate(od, imu, t, t+secs)
        if after is not None:
            out['tilt_'+str(int(secs*10))] = round(math.degrees(math.acos(np.clip(before @ after, -1.,1.))),4)
    return out


def main():
    root, bag, table = map(Path,sys.argv[1:])
    imu = accelerometer(bag)
    out = csv.DictWriter(sys.stdout, "group case exported write_max write_gt3 tilt_6 tilt_10 tilt_20 tilt_40".split(), lineterminator="\n")
    out.writeheader()
    for r in csv.DictReader(table.open()):
        if r['version']!='v173' or not r['case'].startswith('loss'):
            continue
        p, = (root/r['group']).glob(r['case']+'-*.gz')
        out.writerow({**{k:r[k] for k in out.fieldnames[:5]}, **analyze(p,imu)})


if __name__ == "__main__":
    main()

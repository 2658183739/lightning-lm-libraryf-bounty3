"""Locate the source of disagreement on the 6.8s joint outage. All poses are estimates."""
import bisect
import csv
import math
from pathlib import Path
import sys
from audit_writes import records
from score import trace, logpath


def poses(path):
    _, lines = trace(path)
    out = [tuple(map(float, s.split("Odometry sample ")[1].split()[:8]))
           for s in lines if "Odometry sample " in s]
    return out, lines


def angle(p):
    x, y, z, w = p[4:8]
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def vertical(q):
    # R(q)^T times the world vertical. Dot with a body-frame vector to get world z.
    x, y, z, w = q[4:8]
    return 2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)


def rotate(v, q, inverse=False):
    x,y,z,w = q[4:8]
    if inverse:
        w = -w
    a,b,c = v
    tx,ty,tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx


def compute(root):
    ref, _ = poses(logpath(root / "panel", "clean"))
    path, lines = poses(root / "sample_joint680" / "loss130-145.gz")
    resume = records(lines, "GapPrior")[0][0]
    checks = [e[0] for e in records(lines, "GapPlace") if e[5] == 1 and e[0] >= resume-1e-5]
    if not checks: checks = [math.inf]
    writes = [e[0] for e in records(lines, "GapWrite") if e[0] >= resume-1e-5]
    before = max(e[0] for e in path if e[0] < resume-1e-5)
    anchor = None
    for e in path:
        if e[0] < before:
            continue
        i = bisect.bisect_left(ref, (e[0],))
        c = min(ref[max(i-1, 0):i+1], key=lambda p:abs(e[0]-p[0]))
        if abs(e[0]-c[0]) > .005:
            continue
        dx, dy, dz = (a-b for a,b in zip(e[1:4], c[1:4]))
        yaw = angle(e) - angle(c)
        tilt = math.degrees(math.acos(max(-1.,min(1.,sum(a*b for a,b in zip(vertical(e),vertical(c)))))))
        # Offline diagnostic only, never fed to SLAM. Hold the relative transform
        # from the first post-gap frame fixed for the entire segment.
        rigid = None
        if e[0] >= resume-1e-5:
            if anchor is None:
                anchor = e,c
            e0,c0 = anchor
            delta = [a-b for a,b in zip(e[1:4], e0[1:4])]
            corrected = rotate(rotate(delta, e0, inverse=True), c0)
            rigid = math.dist(corrected, [a-b for a,b in zip(c[1:4], c0[1:4])])
        yield dict(rigid_residual=rigid,tilt_diff_deg=tilt,dt_s=e[0]-resume,ref_dt_ms=(e[0]-c[0])*1000,
                   confirmed=int(e[0]>=checks[0]-1e-5),write=int(any(abs(t-e[0])<1e-5 for t in writes)),
                   dx=dx,dy=dy,dz=dz,xy=math.hypot(dx,dy),d3=math.sqrt(dx*dx+dy*dy+dz*dz),
                   yaw_diff_deg=math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))))


if __name__ == "__main__":
    data = list(compute(Path(sys.argv[1])))
    writer = csv.DictWriter(sys.stdout, list(data[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows([{k:round(v,6) if v is not None else '' for k,v in row.items()} for row in data])

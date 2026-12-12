"""Compare tracking against all recorded LIO poses under graph correction.

This is a same-bag consistency check, not an external ground truth.
No point cloud, localization output or supplemental pose selects the reference times.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from evaluate_fixed_libraryf_regions import Trajectory


def digest(x):
    return hashlib.sha256(np.asarray(x, dtype="<f8").tobytes()).hexdigest()


def interp(x, stamps, values):
    return np.column_stack([np.interp(x, stamps, col) for col in values.T])


def indices(time, targets):
    idx = np.searchsorted(time, targets - .0001)
    if (np.any(idx >= len(time)) or np.max(np.abs(time[idx] - targets)) > .0001
            or not np.all(np.diff(idx) > 0)):
        raise ValueError("Cannot match map and LIO timestamps")
    return idx


def evaluate(mapping, tracking, *, series=None):
    graph = np.loadtxt(Path(__file__).resolve().parents[1] / "v14/references/mapping.csv",
                       delimiter=",", usecols=0)
    m = Trajectory(mapping)
    log, = (mapping / "log").glob("lightning-*/details.*")
    samples = re.findall(r"Odometry sample ([^\n]+)", log.read_text(errors="replace"))
    raw = np.array([[float(value) for value in row.split()[:8]] for row in samples])
    if (raw.shape != (10903, 8) or not np.isfinite(raw).all()
            or not np.all(np.diff(raw[:, 0]) > 0) or graph.shape != (718,)):
        raise ValueError("Bad odometry coverage or graph plan")
    t, xyz = raw[:, 0], raw[:, 1:4]
    rot = Rotation.from_quat(raw[:, 4:8])
    k, i = indices(t, graph), indices(m.time, graph)
    # Interpolate the rotation correction and carry the displacement away
    # from the LIO chord through it, as in LaserMapping::ExportKeyframes.
    opt = m.xyz[i]
    correction = m.rotation(m.time[i]) * rot[k].inv()
    rc = Slerp(t[k], correction)(t.clip(t[k[0]], t[k[-1]]))
    position = interp(t, t[k], opt) + rc.apply(xyz - interp(t, t[k], xyz[k]))
    attitude = rc * rot
    views = indices(t, m.time)
    view_error = np.linalg.norm(position[views] - m.xyz, axis=1)
    if np.max(view_error) > .001:
        raise ValueError("Corrected odometry does not match exported views")
    data = np.loadtxt(tracking / "trajectory.txt", ndmin=2)
    if (data.shape[1] != 8 or not np.isfinite(data).all() or not np.all(np.diff(data[:, 0]) > 0)):
        raise ValueError("Bad localization trajectory")
    data = data[(data[:, 0] >= graph[0]) & (data[:, 0] <= graph[-1])]
    x, tracked = data[:, 0], data[:, 1:4]
    projected = interp(x, t, position)
    linear = interp(x, graph, opt)
    chord = np.linalg.norm(tracked - linear, axis=1)
    error = np.linalg.norm(tracked - projected, axis=1)
    angle = np.rad2deg((Rotation.from_quat(data[:, 4:8]).inv() *
                        Slerp(t, attitude)(x.clip(t[0], t[-1]))).magnitude())
    if series is not None:
        series.update(time=x, translation_m=error)
    worst = int(np.argmax(chord))
    j = int(np.searchsorted(graph, x[worst]).clip(1, len(graph) - 1))

    def stats(values):
        return dict(zip(("p50", "p95", "p99", "max"), np.quantile(values, [.5, .95, .99, 1.]).tolist()))

    return dict(odom_rows=len(t), graph_nodes=len(k), samples=len(x),
                odom_sha256=digest(raw), sample_times_sha256=digest(x),
                view_reconstruction_max_m=float(view_error.max()),
                translation_m=stats(error), rotation_deg=stats(angle),
                worst_graph_sample=dict(time_after_first_node_s=float(x[worst] - graph[0]),
                                        interval_s=float(graph[j] - graph[j - 1]),
                                        graph_error_m=float(chord[worst]),
                                        corrected_odom_error_m=float(error[worst]),
                                        reference_separation_m=float(np.linalg.norm(
                                            projected[worst] - linear[worst]))))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("mapping", "tracking", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    result = evaluate(args.mapping, args.tracking)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")

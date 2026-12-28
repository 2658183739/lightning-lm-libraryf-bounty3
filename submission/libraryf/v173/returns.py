"""Paired long outages, including all wait time up to the end of the bag.
The nearest point on the clean past trajectory is only a coverage proxy.
"""
import argparse
import csv
import math
import sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from audit_writes import evaluate, read_refs, readable, records
from score import trace
from challenges import returns


def route_proximity(ref, stamp, gap):
    xyz = np.array(ref)
    past = xyz[xyz[:, 0] < stamp - gap]
    future = xyz[xyz[:, 0] >= stamp]
    if not past.size or not future.size:
        raise ValueError('No pre/post history')
    d = cKDTree(past[:, 1:4]).query(future[:, 1:4])[0]
    result = {'initial_distance_m': float(d[0])}
    for cutoff in (7, 4, 2):
        idx = np.flatnonzero(d < cutoff)
        result[f'near_{cutoff}m_s'] = float(future[idx[0], 0] - stamp) if len(idx) else None
    return result


def audit(root, panel):
    ref, anchor = read_refs(panel)
    for label, spec in returns.items():
        for onset in spec[3]:
            sequence = None
            for tag in ('v172', 'v173'):
                path = root / tag / label / f'loss{onset}-0.gz'
                rec = evaluate(path, spec, ref, anchor)
                key = tuple(rec[k] for k in ('case', 'gap_s', 'joint', 'mask', 'sequence', 'dropped', 'config'))
                if sequence is not None and key != sequence:
                    raise ValueError('Inputs differ: ' + str(path))
                sequence = key
                od, log = trace(path)
                event = records(log, 'GapPrior')[0][0]
                scans = [row for row in records(log, 'GapSurvey') if row[0] >= event - 1e-5]
                times = [row[8] for row in scans]
                if any(t <= 0 or not math.isfinite(t) for t in times):
                    raise ValueError('Bad probe time: ' + str(path))
                # All writes count as unconfirmed if no global match was confirmed.
                # This criterion applies to long joint outages, not to short local repairs.
                rec.update(route_proximity(ref, event, spec[1]))
                rec.update(unconfirmed_writes=rec['writes_before_confirm'] if rec['confirmed'] else rec['writes'],
                           probes=len(scans), seeds=sum(int(x[3]) for x in scans),
                           probe_ms_mean=(sum(times)/len(times) if times else None),
                           probe_ms_max=max(times, default=None))
                yield dict(version=tag, group=label, **{k: readable(v) for k, v in rec.items()})


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('root', type=Path, help='returns/v172 and returns/v173 under this directory')
    p.add_argument('panel', type=Path, help='clean v1.73 panel')
    args = p.parse_args()
    data = list(audit(args.root, args.panel))
    writer = csv.DictWriter(sys.stdout, list(data[0]))
    writer.writeheader()
    writer.writerows(data)

"""Report wall coverage and fitted RMS on original and voxel-balanced clouds."""
import argparse
import itertools
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluate_fixed_libraryf_regions import WALLS, fit_line, read_pcd_xyz


def one_per_voxel(q, res, offset):
    if not len(q):
        return q
    coords = np.floor(q / res + np.array(offset)).astype(np.int64)
    coords -= coords.min(axis=0)
    indices = np.ravel_multi_index(coords.T, coords.max(axis=0) + 1)
    _, i, n = np.unique(indices, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(i, weights=x) / n for x in q.T])


def line(q, axis, bounds):
    hist, edges = np.histogram(q[:, axis], bins=np.arange(*bounds, .4))
    i = hist.argmax()
    center = float((edges[i] + edges[i+1]) * .5)
    patch = q[abs(q[:, axis] - center) < 1.5]
    span = float(np.ptp(np.quantile(patch[:, 1-axis], [.05, .95]))) if len(patch) else 0.
    valid = len(patch) >= 100 and span >= 35.
    return dict(rms_cm=100 * fit_line(patch[:, :2])[3] if valid else None,
                bin_center_m=center, n=len(patch), span_m=span, valid=valid)


def assess(path):
    xyz = read_pcd_xyz(path)
    if not len(xyz) or not np.isfinite(xyz).all():
        raise ValueError(f'empty or invalid input {path}')
    out = {}
    for wall, (axis, bounds, span) in WALLS.items():
        x, y, z = xyz[:, axis], xyz[:, 1-axis], xyz[:, 2]
        q = xyz[(x > bounds[0]) & (x < bounds[1]) & (y > span[0]) & (y < span[1]) & (z > 1.3)]
        rows = {'raw': line(q, axis, bounds)}
        for scale in [.10, .20]:
            vals = []
            for off in itertools.product([0, .5], repeat=3):
                vals.append(dict(offset_fraction=off, **line(one_per_voxel(q, scale, off), axis, bounds)))
            rows[str(scale)] = vals
        out[wall] = rows
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ['reference', 'candidate', 'output']:
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    out = {k: assess(getattr(args, k)) for k in ['reference', 'candidate']}
    with args.output.open('x') as stream:
        json.dump(out, stream, indent=2, allow_nan=False)
        stream.write('\n')
    for tag, walls in out.items():
        for wall, rows in walls.items():
            print(tag, wall, 'raw', rows['raw']['rms_cm'])
            for scale in ['0.1', '0.2']:
                vals = rows[scale]
                ok = all(x['valid'] for x in vals)
                print(' ', scale, np.median([x['rms_cm'] for x in vals]) if ok else 'insufficient span or points')


if __name__ == '__main__':
    main()

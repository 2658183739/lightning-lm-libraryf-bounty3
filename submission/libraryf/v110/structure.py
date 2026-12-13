"""Optional planar returns for inspection. Does not modify any SLAM output."""
from pathlib import Path
import argparse
import json
import sys
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pcd_io import read_pcd_xyz


def mask(xyz, cell=.16, neighbors=24):
    if xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all():
        raise ValueError('expected a finite N x 3 cloud')
    if len(xyz) < neighbors:
        return np.zeros(len(xyz), dtype=bool)
    bins = np.floor(xyz.astype(np.float64) / cell).astype(np.int64)
    bins -= bins.min(axis=0)
    key = np.ravel_multi_index(bins.T, bins.max(axis=0)+1)
    del bins
    _, inv, counts = np.unique(key, return_inverse=True, return_counts=True)
    centers = np.column_stack([np.bincount(inv, weights=x) / counts for x in xyz.T])
    if len(centers) < neighbors:
        return np.zeros(len(xyz), dtype=bool)
    tree = cKDTree(centers)
    ok = np.zeros(len(centers), dtype=bool)
    for start in range(0, len(centers), 16384):
        part = slice(start, start + 16384)
        dist, ids = tree.query(centers[part], k=neighbors)
        points = centers[ids]
        points -= points.mean(axis=1, keepdims=True)
        lam = np.linalg.eigvalsh(points.transpose(0,2,1) @ points / neighbors)
        # Reject isolated fragments, edges with almost no width and volumetric clutter.
        ok[part] = ((dist[:, -1] < 1.6) & (lam[:, 1] > .06*lam[:, 2]) &
                    (lam[:, 0] < .30*lam[:, 1]) & (lam[:, 0] < .10**2))
    return ok[inv]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('dest', type=Path)
    args = parser.parse_args()
    xyz = read_pcd_xyz(args.source)
    selected = xyz[mask(xyz)]
    n = len(selected)
    if not n:
        raise ValueError('insufficient local planar support')
    with args.dest.open('xb') as stream:
        stream.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                      f'WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode())
        selected.astype('<f4').tofile(stream)
    print(json.dumps(dict(source_points=len(xyz), plane_points=n, fraction=n/len(xyz))))


if __name__ == '__main__':
    main()

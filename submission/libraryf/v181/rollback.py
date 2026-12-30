#!/usr/bin/env python3
"""Verify immutable prefix and rollback of individual quarantined map layers."""
import csv
import gzip
import json
import sys
from pathlib import Path


def verify(root, mode, end, fault, gap_s):
    path = root / mode / f'loss{end}-0.gz'
    lines = gzip.open(path, 'rt').read().splitlines()
    info = json.loads(path.with_suffix('.json').read_text())

    def records(tag):
        return [l.split()[len(tag.split()):] for l in lines if l.startswith(tag + ' ')]

    def one(tag):
        matches = records('RecoveryLayer ' + tag)
        assert len(matches) == 1, (path, tag, matches)
        return matches[0]

    before = one('frozen open')
    assert len(before) == 4 and before == one('frozen close'), path
    prefix, count, epoch = one('begin')
    overlay, base, final, start, stop, old, total = one('discard')
    assert base == final == count and start == stop == epoch, path
    assert old == prefix and int(total) > int(old) and int(overlay) > 0, path
    blocked = bool(records('Map export blocked by'))
    rolled = records('RecoveryLayer rollback')
    if fault == 'none':
        assert not records('RecoveryLayer fault'), path
        assert not rolled and not blocked and info['exported'], path
        assert int(one('align')[0]) >= 3, path
    else:
        assert blocked and not info['exported'] and rolled, path
        assert all(x == [prefix] for x in rolled), path
        assert not records('RecoveryLayer align'), path
        assert records('RecoveryLayer fault'), path
        assert all(x == [fault] for x in records('RecoveryLayer fault')), path
        if fault == 'anchor':
            assert records('Map export blocked by quarantine inconsistent re-entry.'), path
        else:
            assert records('Map export blocked by prior quarantine.'), path
            assert 'Quarantine missing independent post-gap support' in lines, path
    return dict(mode=mode, fault=fault, gap_s=gap_s, gap_end=end, mask=info['mask'], cells=count,
                epoch=epoch, historical_kfs=prefix, staged_kfs=int(total)-int(old),
                overlay_cells=overlay, grid_points=before[0], frame_points=before[1],
                grid_fingerprint=before[2], frames_fingerprint=before[3],
                prefix_unchanged=1, rolled_back=int(bool(rolled)), exported=int(info['exported']))


def main(root, out):
    rows = []
    for end in (157, 330, 349, 351):
        short = end == 157
        modes = ('z5end', 'z5no', 'z5bad') if short else ('d2run', 'bad', 'no')
        tests = [verify(root, name, end, fault, 6.8 if short else 24)
                 for name, fault in zip(modes, ('none', 'proof', 'anchor'))]
        for key in ('mask', 'grid_fingerprint', 'frames_fingerprint', 'historical_kfs'):
            assert len({t[key] for t in tests}) == 1, (end, key)
        rows.extend(tests)
    with out.open('w', newline='') as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print('Immutable recovery prefix verified for', len(rows), 'cases')


if __name__ == '__main__':
    main(Path(sys.argv[1]), Path(sys.argv[2]))

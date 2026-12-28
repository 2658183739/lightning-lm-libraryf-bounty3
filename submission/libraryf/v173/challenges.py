"""Additional replay groups. Run in a separate process for each build.
Only panel.py's temporary replay library gets the faults. No DB copies are created.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys

from outage import grid_seconds

groups = {}
for name in ('shadow', 'bias', 'block', 'large', 'predict'):
    groups[name] = (name, 0, False, grid_seconds)

for gap, label, times in [
    (8, '8', (134,137,143,144,150,151,153,157,158,161,165,261)),
    (9, '9', (40,61,81,103,113,123,128,135,138,139,142,145,146,147,149,152,154,156,159,160,162,164,166,172,185,198,216,233,251,270,288,306,323,345)),
    (10, '10', (56,76,97,119,133,141,148,155,163,183,193,212,244,277,328)),
    (12, '12', (134,137,143,144,150,151,153,157,158,161,165,261)),
]:
    for joint in (False, True):
        groups[('joint' if joint else 'lidar') + label] = ('', gap, joint, times)

groups.update(
    hold12=('', 12, True, (67, 99, 212, 261, 304, 118, 235, 274)),
    more12=('', 12, True, (134, 78, 165, 226, 281, 143)),
    away60=('', 60, True, (89,112,150,191,230,267,301,325)),
    back120=('', 120, True, (150,170,190,215,240,260,290,310,330,342,348,353,355)),
    back180=('', 180, True, (332,346,350,352,354)),
)

# Stagger the recovery time across eight disjoint parts of the recording.
# Registered separately from the development groups and scored in full.
# These times are deliberately independent of any estimated pose or match.
additional = {}
for idx, seconds in enumerate((2, 3, 4, 6, 7, 8, 11, 14, 20, 30)):
    times = tuple(52 + 36*j + (idx*7+j*13) % 19 for j in range(8))
    for dual in (False, True):
        label = ('B' if dual else 'L') + str(seconds)
        additional[label] = ('', seconds, dual, times)
# Run to the end, separate output root since some names coincide with 'extended'.
returns = {f'B{sec}': ('', sec, True, stamps) for sec, stamps in (
    (30, (197, 240, 198, 271)), (120, (190, 330, 215, 260)),
    (180, (215, 332, 254, 310)), (60, (152, 273, 150, 191)))}
primary = list(groups)
groups.update(additional)
# Prospectively fixed after the candidate freeze. These are on the same
# route as development. Draw one cut-off per 36 s stratum, independently of
# the previous runs. Keep the separate directed bend regression labelled.
import random
_rng = random.Random(170033)
validation = {}
for _g in (6.8, 9.65, 11.35, 14.75):
    _grid = tuple(46 + 36 * i + _rng.randrange(36) for i in range(8))
    for _j in (False, True):
        _label = ('sample_joint' if _j else 'sample_lidar') + str(round(100 * _g))
        validation[_label] = ('', _g, _j, _grid)
for _g in (9, 11):
    validation['bend' + str(_g)] = ('', _g, False, (163, 165, 167, 168, 169, 332, 335, 337))
groups.update(validation)


def run(args):
    target = Path(args.output)
    panel = Path(__file__).resolve().with_name('panel.py')
    to_end = args.groups == ['returns']
    batch = returns if to_end else groups
    for label in (returns if to_end else (args.groups or primary)):
        mode, gap, dual, times = batch[label]
        dest = target / label
        if dest.exists():
            raise SystemExit('Refusing to overwrite ' + str(dest))
        env = {k: v for k,v in os.environ.items() if k not in
               ('LF_TO_END', 'LF_PANEL_SECONDS', 'LF_SUBSET', 'LF_PANEL_GAP', 'LF_PANEL_JOINT', 'LF_TEST_OFFSET')}
        env['LF_PANEL_SECONDS'] = ','.join(str(t) for t in times)
        if to_end:
            env['LF_TO_END'] = '1'
        if mode:
            env['LF_TEST_OFFSET'] = mode
        else:
            env.update(LF_SUBSET=','.join('loss'+str(t) for t in times),
                       LF_PANEL_GAP=str(gap), LF_PANEL_JOINT=str(int(dual)))
        print('Group', label, flush=True)
        subprocess.run([sys.executable, '-B', str(panel), args.lib, args.kit, args.bag, str(dest),
                        args.cpus, '--grid' if mode else '--grid-outage'], check=True, env=env)

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('lib', 'kit', 'bag', 'output', 'cpus'):
        p.add_argument(key)
    p.add_argument('groups', nargs='*', help="returns, extended, validation or " + ', '.join(groups))
    args = p.parse_args()
    if args.groups == ['extended']:
        args.groups = list(additional)
    if args.groups == ['validation']:
        args.groups = list(validation)
    run(args)

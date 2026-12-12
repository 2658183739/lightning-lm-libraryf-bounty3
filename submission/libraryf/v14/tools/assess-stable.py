"""Report same-route localization consistency after run-stable.sh."""
from pathlib import Path
import argparse
import json

from loc_audit import inspect
from near_keyframes import inspect as keyframes


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('mapping', 'tracking', 'out'):
        p.add_argument(name, type=Path)
    args = p.parse_args()
    report, _ = inspect(args.mapping, args.tracking)
    report['within_3ms'], _ = keyframes(args.mapping, args.tracking)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print('Same-route consistency in metres (not ground truth)')
    print('n, median, p95, max, n>2m:', report['in_map_window'], report['all_m']['p50'],
          report['all_m']['p95'], report['all_m']['max'], report['n_over_2m'])
    print('Last 60 s median:', report['last_60s_m']['p50'])


if __name__ == '__main__':
    main()

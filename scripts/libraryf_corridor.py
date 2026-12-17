"""Derive an opt-in M20 configuration for sparsely featured corridors."""
import argparse
from pathlib import Path
import yaml


def derive(source, output):
    config = yaml.safe_load(source.read_text())
    lio = config['fasterlio']
    if (lio['lidar_type'] != 3 or lio['skip_lidar_num'] != 0
            or lio['motion_model'] != 'inertial'):
        raise ValueError('Expected a full-rate inertial M20 configuration')
    lio.update(point_filter_num=3, filter_size_scan=0.30,
               filter_size_map=0.30, ivox_grid_resolution=0.30)
    with output.open('x') as f:
        yaml.safe_dump(config, f, sort_keys=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    try:
        derive(args.source, args.output)
        print('New M20 preset saved. Check CPU, queue occupancy and map quality before deployment.')
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))

"""Compare unregistered native maps and full odometry across suites."""
import csv
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__import__("os").environ["LF173_SOURCE"])/'scripts'))
from libraryf_runtime import check_map, check_pcd
from score import metrics, trace

def native(folder):
    return folder/'data/map' if folder.name.startswith('online-') else folder/'map'

def settings(folder, q):
    # Allow only the player process ID and its three known ROS remaps to differ.
    data = (folder/'run.yaml').read_bytes()
    if hashlib.sha256(data).hexdigest()!=q['config']:
        raise ValueError('Config changed after run '+str(folder))
    if q['run'].startswith('online-'):
        topics = (('lidar_topic','points','/LIDAR/POINTS'),
                  ('livox_lidar_topic','unused','/livox/lidar'),
                  ('imu_topic','imu','/IMU'))
        text = data.decode('utf8')
        ns = re.findall(r'^  lidar_topic: (/field_replay_[0-9]+)/points$',text,re.M)
        if len(ns)!=1:
            raise ValueError('Unexpected topic namespace '+str(folder))
        for key, suffix, target in topics:
            line = f'  {key}: {ns[0]}/{suffix}'
            if text.splitlines().count(line)!=1:
                raise ValueError('Unexpected topic '+key)
            text = text.replace(line, f'  {key}: {target}')
        data = text.encode('utf8')
    return hashlib.sha256(data).hexdigest()

def collect(exe, roots):
    collected = []
    for root in roots:
        batch = json.loads((root/'qualification.json').read_text())
        for q in batch['rows']:
            folder = root / q['run']
            info = json.loads((folder/'run.json').read_text())
            collected.append((folder, q, info['original_sha256']))
    if len(set((settings(rec[0],rec[1]), rec[1]['library'], rec[2]) for rec in collected)) != 1:
        raise ValueError('Do not compare different recordings, configurations or builds')
    collected.sort(key=lambda r: (r[1]['run'] != 'offline-4', r[1]['run']))
    if len(set(rec[1]['run'] for rec in collected)) != len(collected):
        raise ValueError('Duplicate run name')
    folder, q, _ = collected[0]
    if q['run'] != 'offline-4':
        raise ValueError('Full four-core offline reference missing')
    ref = trace(folder/'details.gz')[0]
    out = subprocess.check_output([exe]+[str(native(p)) for p, _, _ in collected],text=True)
    if len(out.splitlines()) != len(collected):
        raise ValueError('Invalid cloud output')
    for (p, q, _), line in zip(collected, out.splitlines()):
        cloud = native(p)
        raw = trace(p/'details.gz')[0]
        stats = {}
        check_map(cloud, True, stats=stats)
        size, n25, d25, n50, d50 = map(int, line.split())
        if not (stats['tiles'] == len(list(cloud.glob('[0-9]*.pcd')))
                and check_pcd(cloud/'global.pcd') == size and stats['points'] == size > 0):
            raise ValueError('Tile or point mismatch '+str(cloud))
        row = dict(run=q['run'], tiles=stats['tiles'], tile_points=stats['points'],
                   global_points=size, common25=n25, union25=d25, iou25=n25/d25,
                   common50=n50, union50=d50, iou50=n50/d50,
                   raw_equal=int(raw==ref), **metrics(raw, ref, 'raw'))
        yield {k:round(v,6) if isinstance(v,float) else v for k,v in row.items()}

if __name__ == '__main__':
    if len(sys.argv)<3:
        raise SystemExit('python3 maps.py CLOUD_BINARY WORKSTATION [SINGLE] >maps.csv')
    data = list(collect(sys.argv[1], [Path(p) for p in sys.argv[2:]]))
    w = csv.DictWriter(sys.stdout,fieldnames=list(data[0]),lineterminator='\n')
    w.writeheader()
    w.writerows(data)

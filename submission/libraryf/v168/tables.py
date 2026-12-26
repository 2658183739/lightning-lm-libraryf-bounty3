"""Produce compact, dataset-labelled replay and map tables from the audited runs."""
import csv
import json
import sys
from pathlib import Path
from qualification import REV, MANIFEST, EXPECTED, M20, LIB
from score import trace, logpath

def save(path, rows):
    with path.open('x', encoding='utf8', newline='') as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for row in rows for k in row)), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)

def summarize(root, panel, out):
    replays, maps = [], []
    indexes = {}
    for name, file in [('M20','maps.csv'), ('LibraryF','library-map.csv')]:
        with (root/file).open(encoding='utf8') as f:
            for row in csv.DictReader(f):
                key = (name, row['run'])
                if key in indexes or int(row['global_points'])!=int(row['tile_points']):
                    raise ValueError('Invalid map data '+str(key))
                indexes[key] = row
    cases = {'offline':'clean', 'online':'clean', 'drop2':'drop2', 'drop6':'drop6'}
    builds = set()
    for batch in ('workstation','single','library'):
        recording, sha = ('LibraryF',LIB) if batch=='library' else ('M20',M20)
        suite = root/batch
        data = json.loads((suite/'qualification.json').read_text())
        expected = {'offline-4'} if batch=='library' else EXPECTED[batch]
        if {q['run'] for q in data['rows']}!=expected or data['environment']['runtime']!=MANIFEST:
            raise ValueError('Wrong source or suite '+batch)
        for q in data['rows']:
            folder = suite/q['run']
            run = json.loads((folder/'run.json').read_text())
            if q['revision']!=REV or run['original_sha256']!=sha or run['config_sha256']!=q['config']:
                raise ValueError('Mismatched run '+str(folder))
            builds.add(q['library'])
            identity = dict(recording=recording, suite=batch, run=q['run'])
            m = indexes.pop((recording,q['run']))
            if batch=='library':
                for k in list(m):
                    if k.startswith(('common','union','iou','raw_')):
                        m[k]=''
            maps.append({**identity,**m})
            row = dict(identity)
            case = cases.get(q['run'].split('-')[0]) if recording=='M20' else None
            if case:
                if trace(folder/'details.gz')[0]!=trace(logpath(panel,case))[0]:
                    raise ValueError('Panel and installed executable differ '+str(folder))
            row['panel_match']=case or ''
            for k,value in q.items():
                if isinstance(value,dict):
                    row.update({k+'_'+i:v for i,v in value.items()})
                else:
                    row[k] = '+'.join(value) if isinstance(value,list) else value
            replays.append(row)
    if indexes or len(builds)!=1:
        raise ValueError('Extra maps or inconsistent builds')
    out.mkdir(exist_ok=True)
    save(out/'replays.csv', replays)
    save(out/'maps.csv', maps)
    print(len(replays),'runs,',sum(bool(r['panel_match']) for r in replays),'panel cross-checks')

if __name__=='__main__':
    if len(sys.argv)!=4:
        raise SystemExit('python3 tables.py ROOT_OF_THREE_SUITES PANEL_RESULTS NEW_TABLE_DIR')
    summarize(*map(Path,sys.argv[1:]))

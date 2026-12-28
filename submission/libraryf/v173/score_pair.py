"""Score a fresh v172 then v173 gate or full panel in the same results tree."""
import csv
import sys
from pathlib import Path
from score import audit, cases, faults, logpath, reference, save, score, trace

def check_baseline(records):
    # v172 completed all requested stops in the reviewed panel. Do not treat
    # truncated replications of that baseline as a valid zero-error reference.
    clean = next(r['duration'] for r in records if r['case']=='clean')
    if abs(clean-356.697587)>1:
        raise ValueError('Incomplete M20 clean baseline')
    for row in records:
        case = row['case']
        stop = float(faults.get(case, 0))
        span = row['duration']
        complete = (stop-1.5 <= span <= stop) if stop else abs(span-clean) <= 1
        if not complete or row['exitcode'] or row['blocked'] or not row['export']:
            raise ValueError('Review v172 coverage and export for '+case)
        row['coverage_short'] = 0

def main():
    if len(sys.argv) not in (3,4) or (len(sys.argv)==4 and sys.argv[3]!='--partial'):
        raise SystemExit('score_pair.py v172_OR_v173/PANEL OUT.csv [--partial]')
    folder, dest = map(Path,sys.argv[1:3])
    version = folder.parent.name
    if version not in ('v172','v173') or dest.parent!=folder.parent:
        raise ValueError('Expected paired output directories')
    clean = trace(logpath(folder,'clean'))[0]
    ref = reference()
    selected = [n for n in cases if len(sys.argv)==3 or logpath(folder,n).is_file()]
    if len(selected)!=(74 if len(sys.argv)==3 else 14):
        raise ValueError('Unexpected number of inputs')
    records = [score(n,logpath(folder,n),ref,clean) for n in selected]
    if version=='v172':
        check_baseline(records)
    else:
        with (folder.parent.parent/'v172'/dest.name).open(encoding='utf-8') as fp:
            baseline = {r['case']:r for r in csv.DictReader(fp)}
        if set(baseline)!=set(selected):
            raise ValueError('Missing or unpaired cases')
        audit(records,baseline)
    save(dest,records)

if __name__=='__main__':
    main()

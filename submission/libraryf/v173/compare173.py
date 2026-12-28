"""Summarise paired offline replays. All trajectory references are replay proxies.
Use python3 compare173.py REVIEW_DIR [--gate] [--save]."""
import csv,sys,statistics,math
from pathlib import Path
root=Path(sys.argv[1])
def load(name):
    with (root/(name+'.csv')).open(encoding="utf8",newline="") as file: return list(csv.DictReader(file))
def save(name,data):
    if '--save' not in sys.argv:return
    with (root/(name+'.csv')).open('w',encoding="utf8",newline="") as file:
        w=csv.DictWriter(file,list(data[0]),lineterminator='\n');w.writeheader();w.writerows(data)
def pairs(name,fields='group case',checks='mask sequence config'):
    rows={}
    for x in load(name):
        key=tuple(x[f] for f in fields.split())
        group=rows.setdefault(key,{})
        assert x['version'] not in group,key
        group[x['version']]=x
    for key,g in sorted(rows.items()):
        a,b=g['v172'],g['v173']
        for c in checks.split():assert a[c]==b[c],(key,c)
        yield a,b
def diff(a,b):
    return round(float(a)-float(b),6) if a!='' and b!='' else ''
def panel(cases):
    for metric in ('self_peak','self_mean','self_last','raw_abs_dz','fixed_peak','fixed_last'):
        values=[float(x[metric+'_delta']) for x in cases if x[metric+'_delta']]
        print(metric,'better/same/worse',sum(v<0 for v in values),values.count(0),sum(v>0 for v in values),'mean delta %.6f'%statistics.mean(values))
    for x in cases:
        if any(x[k+'_172']!=x[k+'_173'] for k in ['self_peak','raw_abs_dz','export','within3','blocked','coverage_short']):
            print(x['case'],*(' '.join([k, x[k+'_172'], x[k+'_173']]) for k in ['self_peak','self_last','raw_abs_dz']))
def returns():
    data=[]
    for a,b in pairs('returns'):
        assert a['near_2m_s']==b['near_2m_s']
        t={k:a[k] for k in ['group','case','near_2m_s']}
        for version,x in [('old',a),('new',b)]:
            for k in 'confirmed confirm_s resume_write_s probes write_max raw_end unconfirmed_writes'.split():
                t[version+'_'+k]=x[k]
            t[version+'_after_2m_s']=diff(x['confirm_s'],x['near_2m_s'])
        t['faster_s']=diff(a['confirm_s'],b['confirm_s'])
        data.append(t)
    assert len(data)==16
    for p in ['old_','new_']:
        print('long',p,'confirmed',sum(int(x[p+'confirmed']) for x in data),'unconfirmed writes',sum(int(x[p+'unconfirmed_writes']) for x in data))
        for k in ['confirm_s','after_2m_s','write_max','raw_end']:
            ar=[float(x[p+k]) for x in data if x[p+k]!='']
            if ar:print(k,'n,median,max',len(ar),round(statistics.median(ar),6),max(ar))
    print('changed delay',sum(x['faster_s']!=0 for x in data))
    save('return-pairs',data)
def writes(name):
    data=list(pairs(name))
    print(name,len(data))
    keys='covered exported end1 end3 writes compared contaminated_frames protected_writes writes_before_confirm no_global_confirm_frames jump_premature cases_gt1 cases_gt3 frames_gt1 frames_gt3'.split()
    # Combined categories such as all5 overlap the atomic groups.
    from collections import Counter
    counts=Counter(a['group'] for a,b in data)
    summary=[]
    for tag in ('v172','v173'):
        sub=[x for x in load(name+'-summary') if x['version']==tag and x['group'] in counts]
        assert len(sub)==len(counts) and {x['group']:int(x['trials']) for x in sub}==dict(counts)
        assert sum(int(x['trials']) for x in sub)==len(data)
        t=dict(suite=name,version=tag,n=len(data))
        t.update({k:sum(int(x[k]) for x in sub) for k in keys})
        t['peak_write_m']=max([float(x['peak_write_m']) for x in sub if x['peak_write_m']],default='')
        summary.append(t)
        print(tag,*[f'{k}={v}' for k,v in t.items() if k not in ['suite','version','n'] and (v or k in ('writes_before_confirm','frames_gt3'))])
    changed=[]
    for a,b in data:
        if any(a[k]!=b[k] for k in 'write_max raw_end exported confirmed writes_before_confirm jump_unconfirmed_writes'.split()):
            t={k:a[k] for k in ['group','case']}
            for k in 'write_max raw_end exported confirmed writes_before_confirm jump_unconfirmed_writes'.split():
                t[k+'_172']=a[k];t[k+'_173']=b[k]
            changed.append(t)
    print('changed',len(changed))
    if changed:save(name+'-changes',changed)
    return summary
if __name__=='__main__':
    gate='--gate' in sys.argv
    dataset=load(('gate' if gate else 'panel')+'-pairs')
    assert len(dataset)==(14 if gate else 74)
    panel(dataset);returns()
    summary=[]
    for name in (['gate'] if gate else ['writes','validation']):summary.extend(writes(name))
    if not gate:save('coverage',summary)

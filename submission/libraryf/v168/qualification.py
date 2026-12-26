"""Additional local screening. Never labels a run as official acceptance.
Usage: python3 -B qualification.py host SOURCE MODE | audit OUT SUITE
"""
import csv, gzip, json, math, os, platform, re, struct, sys
from pathlib import Path
from inspect_replay import inspect, digest, guard, readcsv, EXPECTED, HEAD, M20, LIB
HERE=Path(__file__).resolve().parent
REV='v1.68.0-rc1'
MANIFEST='0dc7b9f033dab7eae85865de845ce1c575dd2f89b13d02b8cdc1511a6ae7eead'

def host(src, mode):
    distro={}
    for line in Path('/etc/os-release').read_text().splitlines():
        if '=' in line:
            k,v=line.split('=',1)
            distro[k]=v.strip('"')
    cpus=os.sched_getaffinity(0)
    machine=platform.machine()
    ros=os.environ['ROS_DISTRO']
    domain=int(os.getenv('M20_DOMAIN','87'))
    guard(0<=domain<=232,'invalid domain')
    aos=mode in ('aos','check-aos')
    if aos:
        guard((machine,ros,distro.get('ID'),distro.get('VERSION_ID'))==('aarch64','foxy','ubuntu','20.04'),
              'AOS method needs aarch64 Ubuntu 20.04 and ROS 2 Foxy')
        guard({6,7}<=cpus,'need CPU 6 and 7')
    else:
        guard(machine=='x86_64' and ros=='humble','workstation method needs x86-64 Humble')
        if mode in ('workstation','check','library-live'):guard(set(range(6))<=cpus,'need CPU 0-5')
    lib=src/'install/lightning/lib/liblightning.libs.so'
    with lib.open('rb') as f: header=f.read(20)
    guard(header[:6]==b'\x7fELF\x02\x01' and struct.unpack_from('<H',header,18)[0]==(183 if aos else 62),
          'library architecture mismatch')
    guard(not any(k.startswith('LF_EXPERIMENT_') for k in os.environ),'ambient experimental options')
    return dict(machine=machine,ubuntu=distro.get('VERSION_ID'),ros=ros,cpus=sorted(cpus),domain=domain,
                kernel=platform.release(),mode=mode,library=digest(lib),runtime=MANIFEST)

def busy(samples, start, duration):
    # Count high CPU over non-overlapping 1 s spans, separated from save and startup.
    cpu=[(int(r['monotonic_ns'])*1.e-9,float(r['cpu_s'])) for r in samples]
    guard(len(cpu)>=2 and all(b[0]>a[0] and b[1]>=a[1] for a,b in zip(cpu,cpu[1:])),'invalid CPU sample order')
    t0=start*1.e-9
    j=1
    def at(t):
        nonlocal j
        while j<len(cpu) and cpu[j][0]<t:j+=1
        guard(j<len(cpu) and cpu[j-1][0]<=t,'CPU record missing during playback')
        (a,x),(b,y)=cpu[j-1:j+1]
        return x+(y-x)*(t-a)/(b-a)
    guard(duration>10 and cpu[0][0]<=t0 and cpu[-1][0]>=t0+duration,'missing CPU recording')
    val=[at(t0+k) for k in range(math.floor(duration)+1)]
    load=[(b-a)*100 for a,b in zip(val,val[1:])]
    longest=run=0
    for x in load:
        run=run+1 if x>=95 else 0
        longest=max(longest,run)
    return dict(seconds=len(load),mean_cores_percent=round(sum(load)/len(load),3),
                peak_cores_percent=round(max(load),3),seconds_ge_95=sum(x>=95 for x in load),
                longest_ge_95_s=longest,largest_sampling_gap_s=round(max(b[0]-a[0] for a,b in zip(cpu,cpu[1:])),3))

def intervals(path):
    wall=[]
    with gzip.open(path,'rt',errors='replace') as f:
        for line in f:
            m=HEAD.match(line)
            if not m or not m[4].startswith('Odometry sample '):continue
            a,b,c,d=m.groups()
            wall.append(int(a)*3600+int(b)*60+float(c))
    # A host clock adjustment is not a 24-hour estimator stall. Keep it flagged.
    spans = [b-a+(86400 if a>=86340 and b<60 else 0) for a,b in zip(wall,wall[1:])]
    delta = sorted(dt*1000 for dt in spans if dt>0)
    guard(len(delta)>0,'no positive raw wall intervals')
    return dict(n=len(spans),valid=len(delta),nonpositive=len(spans)-len(delta),
                min_signed_ms=round(min(spans)*1000,3),
                p99_ms=round(delta[math.ceil(.99*len(delta))-1],3),
                max_ms=round(delta[-1],3),over_500ms=sum(t>500 for t in delta))

def audit(root,suite):
    guard(suite in set(EXPECTED)|{'any'},'unknown suite')
    keys=sorted(p.parent.relative_to(root).as_posix() for p in root.rglob('summary.json'))
    guard(keys and (suite=='any' or set(keys)==EXPECTED[suite]),'incomplete suite')
    h=json.loads((root/'host.json').read_bytes()) if (root/'host.json').exists() else None
    if suite=='aos':
        guard(h and (h['machine'],h['ros'],h['ubuntu'],h['mode'])==('aarch64','foxy','20.04','aos'),'missing native environment evidence')
    guard(digest(root/'runtime.sha256')==MANIFEST,'wrong root runtime manifest')
    rows=[]
    for key in keys:
        p=root/key
        q=inspect(root,key,suite)
        guard(digest(p/'runtime.sha256')==MANIFEST and q['revision']==REV,'incorrect runtime')
        meta=json.loads((p/'run.json').read_bytes())
        s=json.loads((p/'summary.json').read_bytes())
        if h:
            guard(h['library']==q['library'] and h['runtime']==MANIFEST,'recorded build mismatch')
            if meta['case']=='online':guard(int(meta['domain'])==h['domain'],'domain mismatch')
        flags=list(filter(None,q['review_flags'].split('+')))
        if meta['case']=='online':
            pub=s['publisher']
            guard(pub['saved'],'save failed')
            sensors=readcsv(p/'map/sensor_counts.csv')
            guard(len(sensors)==2 and {r['sensor'] for r in sensors}=={'imu','lidar'},'invalid sensor list')
            if any(int(r['sampled_publishers_max'])!=1 or int(r['query_errors']) for r in sensors):flags.append('publisher_count')
            q['max_publishers']={r['sensor']:int(r['sampled_publishers_max']) for r in sensors}
            q['active_cpu']=busy(readcsv(p/'cpu.csv'),int(pub['start_monotonic']),float(pub['duration']))
            q['raw_log_intervals']=intervals(p/'details.gz')
            if q['active_cpu']['largest_sampling_gap_s']>1.: flags.append('cpu_sampling_gap')
            if q['raw_log_intervals']['nonpositive']:flags.append('wall_clock_nonpositive')
            if q['raw_log_intervals']['over_500ms']:flags.append('log_gap_gt_500ms')
            if len(meta['cpus'])==1 and q['active_cpu']['longest_ge_95_s']>=3:flags.append('busy_single_core')
            q['player_p99_ms']=pub['late_p99_ms']
            q['player_max_ms']=pub['late_max_ms']
        if meta['original_sha256']==M20:
            if abs(q['raw_dz_m'])>1:flags.append('raw_height_gt_1m')
            if q['gap_m']>1:flags.append('saved_endpoint_gt_1m')
        q['flags']=flags
        rows.append(q)
    controls=[r for r in rows if 'online' in r['run'] or 'offline' in r['run']]
    distinct=len(set((r['places_bin'],r['global_pcd']) for r in controls))
    return dict(status='review' if distinct>1 or any(r['flags'] for r in rows) else 'screen_only',
                environment=h,matched_full_outputs=distinct==1 if len(controls)>=2 else None,rows=rows)

if __name__=='__main__':
    try:
        op,path,mode=sys.argv[1:]
        guard(digest(HERE/'runtime.sha256')==MANIFEST,'unrecognized release')
        guard(op in ('audit','host'),'expected audit or host')
        result=(audit if op=='audit' else host)(Path(path),mode)
        print(json.dumps(result,indent=2,allow_nan=False))
        sys.exit(1 if result.get('status')=='review' else 0)
    except (KeyError,ValueError,TypeError,OSError,IndexError,EOFError) as exc:
        print('Invalid evidence: '+str(exc),file=sys.stderr)
        sys.exit(2)

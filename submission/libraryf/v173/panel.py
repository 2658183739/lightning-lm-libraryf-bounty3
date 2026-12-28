"""One-pass, read-only masked replay. No derivative recordings or maps on disk."""
import concurrent.futures as cf,os,sys,subprocess as sp,hashlib,gzip,tempfile,time,sqlite3,json,re
from pathlib import Path
import queue, threading
if not __debug__ or len(sys.argv)<6:
    raise SystemExit("panel.py TEMP_LIB_DIR CHECK_KIT BAG.db3 NEW_OUTPUT CPU_LIST [--outage | --grid | --grid-outage | TEST ...]")
work=Path(__file__).resolve().parent
source=Path.cwd()
tmp,kit,bag,folder=[Path(s).resolve() for s in sys.argv[1:5]]
cpus=[int(i) for i in sys.argv[5].split(',')]
assert len(cpus)==len(set(cpus)) and 1<=len(cpus)<=16 and set(cpus)<=os.sched_getaffinity(0)
assert not any(k.startswith('LF_EXPERIMENT_') for k in os.environ)
workers=len(cpus)
masks=json.loads(gzip.decompress((work/'masks.json.gz').read_bytes()))
faults=dict(q.split(':') for q in 'deep349:0 deep350:0 deep351:0 deep352:0 deep353:0 deep72:85 deep153:169 deep179:200 past327:353 past287:310'.split())
extra=[]
for kind,topic in (('imu',2),('lidar',1)):
    for lvl in (2,6):
        name=kind+str(lvl)
        if name not in sys.argv[6:]:continue
        subset=[(a,b,j) for a,b,j in masks['drop'+str(lvl)][1] if j==topic]
        digest=hashlib.sha256(''.join(f'{i} {j}\n' for a,b,j in subset for i in range(a,b+1)).encode()).hexdigest()
        masks[name]=[digest,subset]
cases=['clean']+list(masks)+list(faults)
grid=sys.argv[6:] in (['--grid'],['--grid-outage'])
outage=sys.argv[6:] in (['--outage'],['--grid-outage'])
if grid:
    from outage import grid_seconds
    if os.getenv("LF_PANEL_SECONDS"):
        grid_seconds=tuple(map(int,os.environ["LF_PANEL_SECONDS"].split(",")))
        assert all(32<=s<=355 for s in grid_seconds)
    faults={'deep'+str(sec):'0' if os.getenv('LF_TO_END')=='1' else str(sec+15) for sec in grid_seconds}
    cases=list(faults)
if outage:
    # Same stops and injections as in the original panel. In addition, withhold
    # the actual LiDAR stream, once with and once without a pose fault.
    if not grid: faults={k:faults[k] for k in ('deep72','deep153','deep179','deep349')}
    cases=list(faults)+['loss'+k[4:] for k in faults]
tests=cases if outage or grid else sys.argv[6:] or cases
if os.getenv("LF_SUBSET"):
    tests=os.environ["LF_SUBSET"].split(',')
assert len(tests)==len(set(tests)) and set(tests)<=set(cases)
folder.mkdir(parents=True)
domain=int(os.getenv('LF_PANEL_DOMAIN','155'))
assert 0<=domain and domain+workers-1<=232
free=queue.Queue()
for i in range(workers):free.put(i)
worker=threading.local()
def startworker():worker.slot=free.get_nowait()
exe=source/'install/lightning/lib/lightning/run_slam_offline'
config=kit/'configs/v155.yaml'
sys.path.insert(0,str(source/'scripts'))
from libraryf_runtime import options
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(config)=='655aeedf6c737a1b45bf84255b4d0a8c49b1eb18049bd212d6a1861fe39d5120'
h=hashlib.sha256()
with bag.open('rb') as fp:
    for block in iter(lambda:fp.read(4<<20),b''):h.update(block)
assert h.hexdigest()=='c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99'
with sqlite3.connect(bag.as_uri()+'?immutable=1&mode=ro',uri=True) as conn:
    rows=conn.execute('SELECT id,topic_id,timestamp FROM messages ORDER BY timestamp,id').fetchall()
assert len(rows)==len(set(t for i,j,t in rows))==75039
topics={i:j for i,j,t in rows}
def job(pair, storage_retry=0):
    # SQLite WAL setup can collide when several independent rosbag readers
    # start together. Desynchronise the first batch, outside timed work.
    if workers > 1 and pair[0] < workers:
        time.sleep(.18 * worker.slot)
    _,arg=pair
    test=arg
    tag='fault' if test in faults else 'natural'
    stop=faults.get(test,'0')
    if outage:stop=faults['deep'+test[4:]]
    limit=float(stop)
    d=tmp/tag
    save=folder
    name=test+'-'+stop
    omit=set()
    mhash=''
    if test in masks:
        mhash,ranges=masks[test]
        h=hashlib.sha256()
        for start,end,j in ranges:
            for i in range(start,end+1):
                assert topics[i]==j and i not in omit
                omit.add(i)
                h.update(f'{i} {j}\n'.encode())
        assert h.hexdigest()==mhash
    if outage:
        assert not omit
        sec=int(test[4:])
        cutoff=rows[0][2]+sec*10**9
        h=hashlib.sha256()
        duration=float(os.environ.get('LF_PANEL_GAP','5'))
        dual=os.environ.get('LF_PANEL_JOINT')=='1'
        assert 1<=duration<=min(300,sec-20)
        for i,j,t in rows:
            if (j==1 or (dual and j==2)) and cutoff-duration*10**9<=t<cutoff:
                omit.add(i)
                h.update(f'{i} {j}\n'.encode())
        rays=sum(topics[i]==1 for i in omit)
        assert duration*10-5<=rays<=duration*10+5
        if dual:assert len(omit)>duration*140
        else:assert rays==len(omit)
        mhash=h.hexdigest()
    lib=d/'liblightning.libs.so'
    with tempfile.TemporaryDirectory(dir=tmp) as path:
        cwd=Path(path)
        seq=cwd/'seq'
        with seq.open('w') as f:
            for i,j,t in rows:
                k=-1 if limit and t-rows[0][2]>limit*1e9 else int(i not in omit)
                f.write(f'{t} {k}\n')
                if k<0:break
        env=dict(os.environ,LD_LIBRARY_PATH=f'{d}:{source}/install/lightning/lib:'+os.environ['LD_LIBRARY_PATH'],LF_SCREEN_SEQUENCE=str(seq),ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID=str(domain+worker.slot),RMW_IMPLEMENTATION='rmw_fastrtps_cpp',ROS_LOG_DIR=str(cwd/'roslog'),FASTRTPS_DEFAULT_PROFILES_FILE=str(kit/'loopback.xml'))
        scheduling=os.getenv('LF_PANEL_SCHEDULING','default')
        assert scheduling in ('default','profile')
        if scheduling=='profile':
            assert workers==1 and os.getenv('LF_PANEL_RUSAGE')=='1'
            env.update(options('slam',cwd,str(cpus[worker.slot])))
        else:
            env.update(options('slam',cwd))
        env['ROS_DOMAIN_ID']=str(domain+worker.slot)
        for k in ('LF_COLD','LF_PAST','LF_DEEP','LF_FAIL_TIME','LF_FAIL_SIGN'):env.pop(k,None)
        env.pop('LF_AUDIT_SINCE',None)
        if outage or tag=='fault':env['LF_AUDIT_SINCE']=test[4:]
        if tag=='fault':
            env.update(LF_COLD='1',LF_PAST='1')
            if test.startswith('deep'):env['LF_DEEP']='1'
            env.update(LF_FAIL_TIME=str(int(test[4:])),LF_FAIL_SIGN=str(1 if int(test[4:])%2 else -1))
        assert str(lib) in sp.check_output(['ldd',exe],env=env,text=True)
        cpu=str(cpus[worker.slot])
        cmd=['taskset','-c',cpu,exe,'--config',config,'--console=plain','--input_bag',bag,'--map_path',cwd/'map']
        start=time.monotonic()
        with (cwd/'out').open('w') as f:
            measure_cpu=os.getenv('LF_PANEL_RUSAGE')=='1'
            if measure_cpu:
                # Single worker only. No other subprocess between these two samples.
                assert workers==1
                import resource
                before=resource.getrusage(resource.RUSAGE_CHILDREN)
            proc=sp.run(cmd,cwd=cwd,env=env,stdout=f,stderr=sp.STDOUT)
            if measure_cpu:
                after=resource.getrusage(resource.RUSAGE_CHILDREN)
                cpu_time=(after.ru_utime-before.ru_utime)+(after.ru_stime-before.ru_stime)
        if proc.returncode:
            print('NONZERO',arg,proc.returncode,(cwd/'out').read_text(errors='replace')[-350:],flush=True)
        log=next((cwd/'log').glob('*/details.*'))
        lines=[x.split('] ',1)[-1] for x in log.read_text(errors='replace').splitlines() if re.search(r'Odometry sample |Gravity odometry |Trust[A-Z]|Gap[A-Z]|History |Tilt evidence|Witness |Sweep |Grade |Reacquire |Recovery |Recovered |Unbounded motion|reseed|HeldTilt|Map saved|BlockFit|FrameFit|TrustedFit|GTrust|Time-resolved turn|Turn bridge',x)]
        lines+=[x.split('] ',1)[-1] for x in log.read_text(errors='replace').splitlines() if 'View verify ' in x or 'View vote ' in x]
        n=sum('Odometry sample ' in x for x in lines)
        if not n and proc.returncode and storage_retry < 2 and "No storage could be initialized" in (cwd/'out').read_text(errors='replace'):
            print('SQLite pre-input retry', arg, storage_retry + 1, flush=True)
            time.sleep(.5 + .29 * worker.slot)
            return job(pair, storage_retry + 1)
        assert n>5
        info=dict(tag=tag,test=test,limit_s=limit,frames=n,elapsed=round(time.monotonic()-start,3),cpu=cpu,mask=mhash,omitted=len(omit),sequence=sha(seq),exe=sha(exe),config=sha(config),library=sha(lib),src=sha(d/'laser_mapping.cc'))
        info.update(offset=os.getenv("LF_TEST_OFFSET",""),joint=bool(outage and dual),gap_s=duration if outage else 0,relock=sha(source/'src/core/lio/relock.cc') if (source/'src/core/lio/relock.cc').is_file() else '')
        if measure_cpu:
            info.update(cpu_process_s=round(cpu_time,6),omp_num=env['OMP_NUM_THREADS'],
                        omp_limit=env.get('OMP_THREAD_LIMIT',''))
        info.update(storage_retry=storage_retry,exitcode=proc.returncode,exported=(cwd/'map/global.pcd').is_file())
        if test in ('clean','drop2','drop6') and info['exported']:
            import shape
            shape.extract(cwd/'map',save/(test+'.xyz.csv.gz'),log)
        for topic,label in ((1,'lidar'),(2,'imu')):
            times=[t for i,j,t in rows if j==topic and i not in omit and (not limit or t-rows[0][2]<=limit*1e9)]
            info[label+'_inputs']=len(times)
            info[label+'_max_bag_gap_s']=max(b-a for a,b in zip(times,times[1:]))/1e9
        if proc.returncode: info['tail']=(cwd/'out').read_text(errors='replace')[-800:]
        with gzip.open(save/(name+'.gz'),'wt',compresslevel=5) as f:f.write('\n'.join(lines)+'\n')
        (save/(name+'.json')).write_text(json.dumps(info,indent=2)+'\n')
        print(arg,n,info['elapsed'],flush=True)
        if (tag=='fault' or outage) and proc.returncode==1 and (outage or 'GapInject ' in '\n'.join(lines)) and not info['exported'] and 'Map export blocked by unresolved tracking' in info['tail']:return 0
        return proc.returncode
with cf.ThreadPoolExecutor(max_workers=workers,initializer=startworker) as pool:
    codes=list(pool.map(job,enumerate(tests)))
    if any(codes):sys.exit(1)

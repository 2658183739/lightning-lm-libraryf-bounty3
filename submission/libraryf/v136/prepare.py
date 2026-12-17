"""Register local builds without modifying official source, metrics, masks or replay."""
import json,shutil,sys,re
from pathlib import Path
root=Path(sys.argv[1]).resolve()
kit=root/'kit'
local=root/'local-kit'
shutil.copytree(kit,local,dirs_exist_ok=True)
versions=json.loads((kit/'versions.json').read_text())
for v,src in [('v129',root/'ref129'),('v130',root/'fixed')]:
    if not (src/'SOURCE_COMMIT').exists():continue
    commit=(src/'SOURCE_COMMIT').read_text().strip()
    assert re.fullmatch('[0-9a-f]{40}',commit)
    versions[v]=dict(repository='local',commit=commit,revision=v)
    shutil.copyfile(kit/'configs/390.yaml',local/f'configs/{v}.yaml')
(local/'versions.json').write_text(json.dumps(versions,indent=2))
p=local/'run.py'
s=p.read_text()
assert s.count("if v=='390':")==1
p.write_text(s.replace("if v=='390':","if v in ('390','v129','v130'):").replace("or v!='390'","or v not in ('390','v129','v130')"))

s=p.read_text()
p.write_text(s.replace("temp = out/'masked.db3'", """temp = Path(os.environ.get('M20_MASK_DIR',out))/('masked-%d.db3'%os.getpid())"""))

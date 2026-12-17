set -eo pipefail
o=$(realpath "$(dirname "$0")")
python3 - "$o" <<'PY'
import subprocess,shlex,sys
from pathlib import Path
o=Path(sys.argv[1])
p=Path('build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make')
a=[]
for line in p.read_text().splitlines():
    if line.startswith(('CXX_DEFINES =','CXX_INCLUDES =','CXX_FLAGS =')):
        a+=shlex.split(line.split(' =',1)[1])
a=[k for k in a if not k.startswith(('-DLF_HAVE_ZSTD','-flto','-Werror','-DNDEBUG','-O'))]
for name,features in [('fallback',[]),('zstd',['-DLF_HAVE_ZSTD=1','-lzstd'])]:
    print('test',name,flush=True)
    dest=Path('build')/('test-'+name)
    subprocess.run(['g++',*a,'-std=c++17','-UNDEBUG','-O1','-ffunction-sections','-fdata-sections','-Wl,--gc-sections',str(o/'key-test.cc'),'-o',str(dest),*features,'-lglog','-lfmt','-pthread'],check=True)
    subprocess.run([str(dest)],check=True)
PY

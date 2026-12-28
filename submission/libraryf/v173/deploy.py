"""Post-build check, requires 'source scripts/setup.bash' and a verified kit copy."""
from pathlib import Path
import ast
import hashlib
import json
import os
import platform
import struct
import subprocess
import sys

here = Path(__file__).resolve().parent
src = Path(os.environ["LF173_SOURCE"])
sys.path.insert(0, str(here))
from qualification import host, MANIFEST, REV

def check(ok, message):
    if not ok:
        raise ValueError(message)

def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ('check', 'check-aos'):
        raise ValueError('python3 deploy.py check|check-aos OUTPUT_OF_CHECK')
    mode = sys.argv[1]
    dest = Path(sys.argv[2])
    kit = dest / 'kit'
    check(sys.version_info >= (3, 8), 'Python 3.8 or later required')
    env = host(src, mode)
    check(env == json.loads((dest/'host.json').read_text()), 'preflight host changed')
    check(hashlib.sha256((here/'runtime.sha256').read_bytes()).hexdigest() == MANIFEST,
          'runtime list changed')
    subprocess.run(['sha256sum', '-c', '--quiet', str(here/'runtime.sha256')], cwd=src, check=True)
    check(json.loads((kit/'versions.json').read_text())['v155']['revision'] == REV,
          'wrong kit revision')
    candidates = sorted(here.glob('*.py')) + sorted(kit.glob('*.py')) + [src/'scripts/libraryf_runtime.py']
    for p in candidates:
        text = p.read_text(encoding='utf-8')
        ast.parse(text, filename=str(p), feature_version=(3, 8))
        for word in ('.remove'+'prefix(', '.remove'+'suffix(', '.is_relative'+'_to('):
            check(word not in text, 'post-3.8 API in '+str(p))
    libs = src/'install/lightning/lib'
    mainlib = libs/'liblightning.libs.so'
    checked = {}
    for name in ('run_slam_online', 'run_slam_offline', 'run_loc_online', 'run_loc_offline'):
        exe = libs/'lightning'/name
        with exe.open('rb') as fp:
            header = fp.read(20)
        check(header[:6] == b'\x7fELF\x02\x01' and
              struct.unpack_from('<H', header, 18)[0] == (183 if mode=='check-aos' else 62),
              'ELF architecture mismatch '+name)
        env2 = dict(os.environ, LD_LIBRARY_PATH=str(libs)+':'+os.getenv('LD_LIBRARY_PATH',''))
        out = subprocess.check_output(['ldd', str(exe)], text=True, env=env2)
        check('not found' not in out and any(row.strip().startswith('liblightning.libs.so => ')
              and Path(row.split()[2]).samefile(mainlib) for row in out.splitlines()),
              'wrong library or missing dependency in '+name)
        checked[name] = hashlib.sha256(exe.read_bytes()).hexdigest()
    print(json.dumps(dict(revision=REV, mode=mode, python=platform.python_version(),
                          syntax_checked=len(candidates), binaries=checked, host=env), indent=2))

if __name__ == '__main__':
    try:
        main()
    except (KeyError, OSError, ValueError, SyntaxError, subprocess.SubprocessError) as exc:
        sys.exit('Deployment check failed: '+str(exc))

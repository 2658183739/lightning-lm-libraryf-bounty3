"""Materialize the tested adapters from a local copy of the M20 guide kit."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

ORIGINAL = {'configs/390.yaml': '655aeedf6c737a1b45bf84255b4d0a8c49b1eb18049bd212d6a1861fe39d5120',
 'loopback.xml': '55221550507086a0b21b07686439944634ff0f54410c6f45034b0b22718a1100',
 'masks/2.txt': '55ff6b02cfbe8aef75eec1d203b1580445c7f9a3cde026e7e658c900e5d4ad1f',
 'masks/6.txt': 'a73f88af1f1a77a7a7c86527a9e08a93af78c15d0c73c56dd5b3824655133f3a',
 'paced.py': 'b5aacbd4c41c117b6365c8c4df1c5733a09f6a42e66994c31ba75fa4cb56ebcb',
 'run.py': '52b24fa9cfeaf025128f21d631202efd5d8c26f555300fa38dce454878d222ff',
 'windows.py': '866fb69ade03d8384309771f54d28a616cbd0899ff6650312bf6082d820b1c0e'}

ADAPTED = {'field': {'configs/390.yaml': '655aeedf6c737a1b45bf84255b4d0a8c49b1eb18049bd212d6a1861fe39d5120',
           'loopback.xml': '55221550507086a0b21b07686439944634ff0f54410c6f45034b0b22718a1100',
           'masks/2.txt': '55ff6b02cfbe8aef75eec1d203b1580445c7f9a3cde026e7e658c900e5d4ad1f',
           'masks/6.txt': 'a73f88af1f1a77a7a7c86527a9e08a93af78c15d0c73c56dd5b3824655133f3a',
           'paced.py': 'b5aacbd4c41c117b6365c8c4df1c5733a09f6a42e66994c31ba75fa4cb56ebcb',
           'run.py': '2050bdb749c7a9917f015f924dcb6b337f092bb2d30cf2c42b43e188d8d9f673',
           'windows.py': '866fb69ade03d8384309771f54d28a616cbd0899ff6650312bf6082d820b1c0e'},
 'library': {'configs/390.yaml': '655aeedf6c737a1b45bf84255b4d0a8c49b1eb18049bd212d6a1861fe39d5120',
             'loopback.xml': '55221550507086a0b21b07686439944634ff0f54410c6f45034b0b22718a1100',
             'paced.py': '2c57703145b571346f9ef47635e9151327d72de31a65ea93ac1b003c4276e9ef',
             'run.py': '1717e822f0fda89dc599e3f2f8d9c65b6ae8d0cd85993017ec658ba727abda5c',
             'windows.py': '866fb69ade03d8384309771f54d28a616cbd0899ff6650312bf6082d820b1c0e'}}

EDITS = {'field': {'run.py': [(42,
                       43,
                       '    temp = '
                       "Path(os.environ.get('M20_MASK_DIR',out))/('masked-%d.db3'%os.getpid())\n"),
                      (76,
                       77,
                       "    with (mapdir/'places.bin').open('rb') as binary: "
                       "data=b''.join(iter(lambda:binary.read(262144),b''))\n"),
                      (129,
                       130,
                       "    check(not args.no_loop or v not in ('v155',),'This build requires loop "
                       "closing')\n"),
                      (170, 171, "    if v in ('v155',):\n")]},
 'library': {'paced.py': [(1, 1, 'from prefetch import rows\n'),
                          (17, 18, " streams={3:('/LIDAR/POINTS',PointCloud2,16),2:('/IMU',Imu,1000)}\n"),
                          (20,
                           21,
                           " actual=dict(db.execute('select id,name from topics where id in (2,3)'))\n"),
                          (22, 23, " assert actual=={3:'/LIDAR/POINTS',2:'/IMU'}\n"),
                          (38,
                           39,
                           " for idx,ts,data in rows(path,'select topic_id,timestamp,data from messages "
                           "where topic_id in (2,3) order by timestamp,id'):\n")],
             'run.py': [(9,
                         11,
                         "BAG_SHA = '2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0'\n"
                         "TOPICS = {1:'/tf',3:'/LIDAR/POINTS', 2:'/IMU'}\n"),
                        (26,
                         28,
                         "        bag /= 'libraryf_0.db3'\n"
                         "    check(bag.is_file() and sha(bag)==BAG_SHA, 'Missing or different "
                         "libraryf_0.db3')\n"),
                        (30,
                         31,
                         "        check(dict(db.execute('SELECT topic_id,count(*) FROM messages GROUP BY "
                         "topic_id'))=={1:11098,2:213167,3:11098}, 'Different counts')\n"),
                        (35,
                         63,
                         '    check(case in ("offline","online"), "LibraryF full input only")\n'
                         '    yield bag,{1:11098,2:213167}\n'),
                        (76,
                         77,
                         "    with (mapdir/'places.bin').open('rb') as binary: "
                         "data=b''.join(iter(lambda:binary.read(262144),b''))\n"),
                        (129,
                         130,
                         "    check(not args.no_loop or v not in ('v155',),'This build requires loop "
                         "closing')\n"),
                        (170, 171, "    if v in ('v155',):\n"),
                        (186,
                         186,
                         '        if online:\n'
                         '            env["LF_EXPERIMENT_REPLAY_MATCH"]="1"\n'
                         '            (out/"ready.json").write_text("{}")  # trace only, no extra '
                         'discovery timer writes\n'),
                        (190, 191, "                try:meta['player_exit']=pub.wait(timeout=1600)\n")]}}

PREFETCH = 'a33a90716f342a5f12ab7994537379896b35ac06cf09041bbd3962cb988ccf2b'


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kit", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("mode", choices=ADAPTED)
    parser.add_argument("source", type=Path)
    args = parser.parse_args()
    files = {}
    for name, expected in ADAPTED[args.mode].items():
        data = (args.kit / name).read_bytes()
        if digest(data) != ORIGINAL[name]:
            raise SystemExit(f"Unexpected kit file {name}. Check the guide version and line endings.")
        if name in EDITS[args.mode]:
            lines = data.decode().splitlines(keepends=True)
            for i, j, replacement in reversed(EDITS[args.mode][name]):
                lines[i:j] = [replacement]
            data = "".join(lines).encode()
        if digest(data) != expected:
            raise SystemExit(f"Adapter verification failed for {name}")
        files[name.replace("390.yaml", "v155.yaml")] = data
    if args.mode == "library":
        files["prefetch.py"] = Path(__file__).with_name("prefetch.py").read_bytes()
        if digest(files["prefetch.py"]) != PREFETCH:
            raise SystemExit("Unexpected prefetch.py")
    marker = args.source / "SOURCE_COMMIT"
    if (args.source / ".git").exists():
        commit = subprocess.check_output(
            ["git", "-C", str(args.source), "rev-parse", "HEAD"], text=True).strip()
    elif marker.is_file():
        commit = marker.read_text().strip()
    else:
        commit = "runtime-sha256-" + digest(Path(__file__).with_name("runtime.sha256").read_bytes())
    version = {"repository": "local", "revision": "v1.73.0-rc1", "commit": commit,
               "slam_cc_sha256": digest((args.source / "src/core/system/slam.cc").read_bytes())}
    files["versions.json"] = (json.dumps({"v155": version}, indent=2) + "\n").encode()
    args.output.mkdir()
    for name, data in files.items():
        out = args.output / name
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(data)
    print(f"Verified {args.mode} adapter for {commit}")


if __name__ == "__main__":
    main()

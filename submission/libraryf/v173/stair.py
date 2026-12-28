"""Small extra M20 stair recording. The same-bag localization is a smoke test only."""
from pathlib import Path
import os, sys, subprocess, csv
import numpy as np
sys.path.insert(0, str(Path.cwd() / "scripts"))
from libraryf_runtime import options
from global_init import digest, snapshot


def main(bag, kit, out, cpus, domain):
    config = kit / "configs/v155.yaml"
    out.mkdir()
    table = []
    data = out / "map"
    for mode in ("slam", "localize"):
        dest = out / mode
        dest.mkdir()
        name = "run_slam_offline" if mode == "slam" else "run_loc_offline"
        env = {k: v for k, v in os.environ.items() if not k.startswith("LF_EXPERIMENT_")}
        env.update(options(mode, dest, cpus))
        env.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=domain, ROS_LOG_DIR=str(dest / "roslog"),
                   FASTRTPS_DEFAULT_PROFILES_FILE=str(kit / "loopback.xml"))
        trajectory = dest / "output.tum"
        cmd = ["taskset", "-c", cpus, Path("bin", name).resolve(), "--config", config,
               "--console=plain", "--input_bag", bag, "--map_path", data]
        if mode == "localize":
            before = snapshot(data)
            cmd += ["--global_init", "--trajectory", trajectory]
        with (dest / "console.log").open("wb") as f:
            subprocess.run(cmd, env=env, cwd=dest, stdout=f, stderr=subprocess.STDOUT, check=True, timeout=120)
        if mode == "slam":
            log, = (dest / "log").glob("*/details.*")
            lines = log.read_text(errors="replace").splitlines()
            def samples(key):
                return np.asarray([list(map(float, line.split(key, 1)[1].split())) for line in lines if key in line])
            raw, gravity = samples("Odometry sample "), samples("Gravity odometry ")
            up = gravity[0, -3:]
            assert abs(np.linalg.norm(up) - 1) < .01
            sets = [("raw", raw), ("gravity", gravity)]
        else:
            assert snapshot(data) == before
            sets = [("global_loc", np.loadtxt(trajectory, ndmin=2))]
        for stream, a in sets:
            assert len(a) > 1 and np.isfinite(a).all()
            delta = a[-1, 1:4] - a[0, 1:4]
            dt = np.diff(a[:, 0])
            table.append(dict(stream=stream, n=len(a), span_s=a[-1, 0]-a[0, 0],
                              nonincreasing=int(np.sum(dt <= 0)), max_gap_s=dt.max(),
                              max_translation_m=np.linalg.norm(np.diff(a[:, 1:4], axis=0), axis=1).max(),
                              dx=delta[0], dy=delta[1], dz=delta[2],
                              raw_projected_on_first_up_m=delta @ up if stream == "raw" else "",
                              bag_sha256=digest(bag), config_sha256=digest(config)))
    writer = csv.DictWriter(sys.stdout, fieldnames=table[0].keys())
    writer.writeheader()
    writer.writerows(table)


if __name__ == "__main__":
    main(*(Path(x).resolve() for x in sys.argv[1:4]), *sys.argv[4:])

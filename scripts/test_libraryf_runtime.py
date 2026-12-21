"""Run with python3 scripts/test_libraryf_runtime.py (PyYAML, no ROS needed)."""
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest

from libraryf_audit import audit, read_console, trajectory, transport
from libraryf_runtime import check_map, cloud_time, options, timing


class ReplayTest(unittest.TestCase):
    def test_replay_config(self):
        import yaml
        from libraryf_runtime import replay_config
        base = "common: {sensor_qos: best_effort, hz: 10}\nother: 123\n"
        for qos in ("best_effort", "reliable"):
            self.assertEqual(yaml.safe_load(replay_config(base, qos)),
                             {"common": {"sensor_qos": qos, "hz": 10}, "other": 123})
        with self.assertRaises(ValueError):
            replay_config(base, "auto")
        with self.assertRaises(ValueError):
            replay_config(base.replace("best_effort", "reliable"), "best_effort")


class MemoryTest(unittest.TestCase):
    def test_container_limit(self):
        from libraryf_runtime import memory_headroom
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            meminfo = base / "meminfo"
            meminfo.write_text("MemAvailable: 8388608 kB\n")
            read = lambda: memory_headroom(meminfo, base)
            self.assertEqual(read(), 8 * 1024**3)
            ceiling = base / "memory.max"
            ceiling.write_text("max")
            self.assertEqual(read(), 8 * 1024**3)
            ceiling.write_text(str(6 * 1024**3))
            self.assertEqual(read(), 0)
            (base / "memory.current").write_text(str(2 * 1024**3))
            self.assertEqual(read(), 4 * 1024**3)
            ceiling.write_text("max")
            (base / "memory").mkdir()
            (base / "memory/memory.limit_in_bytes").write_text("1048576")
            usage = base / "memory/memory.usage_in_bytes"
            usage.write_text("786432")
            self.assertEqual(read(), 262144)
            usage.write_text("1114112")
            self.assertEqual(read(), 0)
            usage.write_text("unknown")
            self.assertEqual(read(), 0)


class RuntimeTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.index = self.root / "index.txt"
        self.index.write_text("0 0 0\n0 0 0 0.pcd\n# functional points\n")
        header = (b"FIELDS x y z intensity timestamp\nSIZE 4 4 4 4 8\nTYPE F F F F F\n"
                  b"COUNT 1 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n")
        for name in ["global.pcd", "0.pcd"]:
            (self.root / name).write_bytes(header + bytes(24))
        self.places = self.root / "places.bin"
        self.places.write_bytes(struct.pack("<8sIIIQ", b"LLMPLACE", 1, 0x01020304, 1, 0)
                                + bytes(56 + 1200 * 4))
        self.console = self.root / "console.log"
        self.console.write_text(f"Detailed log: {self.root}\nLightning-LM | Localization online | "
                                "stopped | 70 s | received 452/8301 | LIO updates 397 | "
                                "matches 2/2 | score 2.29 accepted | warnings 0 | errors 0\n")
        self.details = self.root / "details.log"
        self.details.write_text("normal\n")
        self.track = self.root / "traj.tum"
        self.track.write_text("1 0 0 0 0 0 0 1\n2 0 0 0 0 0 0 1\n")
        self.out = self.root / "outputs.csv"
        self.out.write_text("stream,wall_ns,stamp_ns,frame,child,x,y,z,qx,qy,qz,qw\n"
                            "pose,1,1,map,,0,0,0,0,0,0,1\ntf,2,1,map,base_link,0,0,0,0,0,0,1\n"
                            "tf,3,2,map,base_link,0,0,0,0,0,0,1\npose,4,2,map,,0,0,0,0,0,0,1\n")

    def test_timestamps(self):
        for marker, order in [(1, "<"), (0, ">")]:
            self.assertEqual(cloud_time(bytes([0, marker, 0, 0]) + struct.pack(order + "iI", 2, 3)),
                             2000000003)
        self.assertIsNone(cloud_time(b""))
        self.assertIsNone(cloud_time(b"\0\1\0\0" + struct.pack("<iI", 0, 10**9)))
        data = {"lidar": [1, 3, 2], "imu": [1, 2, 3]}
        self.assertFalse(timing(data, [1, 1])["issues"])
        self.assertTrue(timing(data, [1, 2])["issues"])
        for other in [[4, 5], [1, 1], [1, None]]:
            self.assertTrue(timing(dict(data, imu=other), [1, 1])["issues"])

    def test_modes(self):
        key = "LF_EXPERIMENT_MONOTONIC_POSE"
        self.assertNotIn(key, options("slam", self.root))
        self.assertEqual(options("localize", self.root)[key], "1")

    def test_map(self):
        self.assertEqual(check_map(self.root, True), 1)
        self.places.write_bytes(self.places.read_bytes()[:-1])
        self.assertRaises(ValueError, check_map, self.root, True)
        self.assertEqual(check_map(self.root, False), 1)
        tile = self.root / "0.pcd"
        tile.write_bytes(tile.read_bytes()[:-1])
        self.assertRaises(ValueError, check_map, self.root, False)

    def test_duplicate_tile(self):
        self.index.write_text("0 0 0\n0 0 0 0.pcd\n0 0 0 0.pcd\n# functional points\n")
        self.assertRaises(ValueError, check_map, self.root, True)

    def test_output(self):
        valid = self.out.read_text()
        self.assertTrue(transport(self.out)["clean"])
        for changed in [valid.replace("pose,4,2", "pose,4,1"),
                        valid.replace("pose,4,2,map,,0", "pose,4,2,map,,1"),
                        valid.split("pose,4")[0]]:
            self.out.write_text(changed)
            self.assertFalse(transport(self.out)["clean"])

    def test_output_stall(self):
        self.out.write_text(self.out.read_text().replace("pose,4,2", "pose,600000004,2"))
        report = audit(self.console, map_path=self.root, tum=self.track, outputs=self.out, max_wall_gap=.5)
        self.assertEqual(report["transport"]["gaps_over_100_250_500_ms"]["pose"], [1, 1, 1])
        self.assertEqual(report["status"], "FAIL")
        self.assertEqual(audit(self.console, map_path=self.root, tum=self.track,
                               max_wall_gap=.5)["status"], "FAIL")

    def test_invalid_trajectory(self):
        for row in ["1 0 0 0 0 0 0 1", "2 nan 0 0 0 0 0 1", "2 0 0 0 0 0 0 2"]:
            self.track.write_text("1 0 0 0 0 0 0 1\n" + row + "\n")
            self.assertRaises(ValueError, trajectory, self.track)

    def test_health(self):
        params = dict(console=self.console, map_path=self.root, tum=self.track, global_init=True)
        self.assertEqual(audit(**params)["status"], "REVIEW")
        params["outputs"] = self.out
        self.assertEqual(audit(**params, expected=[452, 8301])["status"], "CLEAN")
        self.assertEqual(audit(**params, expected=[453, 8301])["status"], "FAIL")
        self.assertEqual(audit(**params, max_gap=.5)["status"], "FAIL")
        self.details.write_text("Late lidar unbracketed\n")
        self.assertEqual(audit(**params)["status"], "REVIEW")
        self.details.write_text("queue overflow dropped 2\n")
        self.assertEqual(audit(**params)["status"], "FAIL")
        self.console.write_text(self.console.read_text().replace("stopped", "running"))
        self.assertRaises(ValueError, read_console, self.console)

    def test_startup(self):
        kw=dict(console=self.console,map_path=self.root,tum=self.track,outputs=self.out)
        self.assertEqual(audit(**kw,max_startup=1)["status"],"FAIL")
        self.details.write_text("get cloud at 0.5, latest imu: 0.51\nget cloud at 0.7, latest imu: 0.71\n")
        a=audit(**kw,max_startup=.5)
        self.assertEqual(a["first_fix_sensor_s"],.5)
        self.assertEqual(a["status"],"CLEAN")
        self.assertEqual(audit(**kw,max_startup=.49)["status"],"FAIL")
        self.details.write_text("get cloud at 1.2, latest imu: 1.25\n")
        self.assertEqual(audit(**kw)["status"],"FAIL")

    def test_late_history(self):
        kw=dict(console=self.console,map_path=self.root,tum=self.track,outputs=self.out)
        s=("Late lidar buffered 101 fresh 101\nLate lidar checked 101 supported 76 accepted 1 bracket_s 0.1 history 1\n"
           "Late lidar buffered 90 fresh 90\nLate lidar checked 90 supported 64 accepted 1 bracket_s 0.15 history 0\n")
        self.details.write_text(s)
        a=audit(**kw)
        self.assertEqual(a["status"],"CLEAN")
        self.assertEqual([a["details"][k] for k in ("checked","supported_scans","history_checked","history_supported")],[2,2,1,1])
        self.details.write_text(s.replace("accepted 1","accepted 0",1))
        a=audit(**kw)
        self.assertEqual(a["details"]["history_supported"],0)
        self.assertEqual(a["status"],"REVIEW")

    def test_flags(self):
        for mode in ("localize","slam"):
            env=options(mode,self.root)
            self.assertEqual(env["LF_EXPERIMENT_LATE_HISTORY"],"1")
            self.assertEqual("LF_EXPERIMENT_STARTUP_NDT" in env,mode=="localize")
            self.assertEqual("LF_EXPERIMENT_LOCALIZATION_COAST" in env, mode == "localize")
            self.assertEqual("LF_EXPERIMENT_GAP_COAST" in env, mode == "slam")
            self.assertEqual(env.get("MALLOC_MMAP_THRESHOLD_"), "2097152" if mode == "slam" else None)
            self.assertEqual(env["MALLOC_TRIM_THRESHOLD_"], "4194304" if mode == "slam" else "131072")
            if mode=="localize":
                self.assertEqual(env["OMP_THREAD_LIMIT"],"2")
                self.assertEqual(env["OMP_WAIT_POLICY"],"PASSIVE")

    def test_single_cpu_localization(self):
        from unittest.mock import patch
        with patch("os.cpu_count", return_value=4):
            env = options("localize", self.root, "0")
            self.assertEqual(env["MALLOC_MMAP_THRESHOLD_"], "4194304")
            self.assertEqual(env["MALLOC_TRIM_THRESHOLD_"], "8388608")
            self.assertEqual(env["OMP_THREAD_LIMIT"], "1")

    def test_live(self):
        from libraryf_runtime import live_window
        streams = dict(lidar=[.1, .5, .9], imu=[i / 25. for i in range(24)])
        self.assertFalse(live_window(streams, 1.)["live_issues"])
        self.assertEqual(len(live_window(streams, 2.)["live_issues"]), 2)
        for bad in ([], [.8, .9], [.97, .98, .99]):
            stale = dict(streams, lidar=bad)
            self.assertEqual(len(live_window(stale, 1.)["live_issues"]), 1)

    def test_load(self):
        from unittest.mock import patch
        with patch("os.cpu_count", return_value=8):
            for value in ("7", "7-7", "7,7"):
                env = options("slam", self.root, value)
                self.assertEqual(env["OMP_THREAD_LIMIT"], "1")
                self.assertIn("LF_EXPERIMENT_PREVIEW_BUDGET", env)
            self.assertEqual(options("localize", self.root, "4-7")["OMP_THREAD_LIMIT"], "2")
            self.assertRaises(ValueError, options, "slam", self.root, "6-4")
            self.assertRaises(ValueError, options, "slam", self.root, "8")

    def test_runtime_events(self):
        from libraryf_audit import read_details
        (self.root / "details.1").write_text(
            "I1215 23:59:59.800000   1 test.cc:1] get cloud at 5.5, latest imu: 5.5\n"
            "I1216 00:00:00.300000   1 test.cc:2] localization init success, confidence 1.2\n"
            "I1216 00:00:00.400000   1 test.cc:3] localization init success, confidence 1.4\n"
            "Tile prefetch used id=3\nPrepared target used, tiles=7\n"
            "Preview samples: peak_messages=105 peak_bytes=3021\n")
        info = read_details(self.root)
        self.assertEqual(info["first_init_log_s"], .5)
        self.assertEqual((info["tile_hits"], info["prepared_targets"]), (1, 1))
        self.assertEqual((info["peak_messages"], info["peak_bytes"]), (105, 3021))

    def test_target_gate(self):
        from unittest.mock import patch
        with patch("os.cpu_count", return_value=8):
            def enabled(cpus, mib, selected="prefetch"):
                plan = dict(selected=selected, available_bytes=mib * 1024**2)
                return "LF_EXPERIMENT_WARM_TARGET" in options("localize", self.root, cpus, plan)
            self.assertTrue(enabled("2-3", 3072))
            self.assertFalse(enabled("2-3", 3071))
            self.assertFalse(enabled("2", 4096))
            self.assertFalse(enabled("2-3", 4096, "resident"))
            self.assertFalse(enabled("2-3", 4096, "legacy"))

    def test_map_choice(self):
        from libraryf_runtime import select_map
        import yaml
        cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/m20_pro.yaml").read_text())
        cfg["system"]["with_ui"] = False
        cfg["loop_closing"]["optimize_on_every_keyframe"] = False
        cfg["fasterlio"]["skip_lidar_num"] = 2
        def check(mib, policy, expected):
            original = yaml.safe_dump(cfg)
            text, plan = select_map(original, self.root, True, policy, mib * 1024**2)
            self.assertEqual(plan["selected"], expected)
            if expected == "resident":
                self.assertEqual(yaml.safe_load(text)["maps"]["load_map_size"], 8)
            else:
                self.assertEqual(text, original)
            env = options("localize", self.root, map_plan=plan)
            self.assertEqual("LF_EXPERIMENT_TILE_LAZY" in env, expected in ("prefetch", "lazy"))
            self.assertEqual("LF_EXPERIMENT_TILE_PREFETCH" in env, expected == "prefetch")
        check(2048, "auto", "resident")
        check(2047, "auto", "prefetch")
        check(512, "tiled", "prefetch")
        check(511, "auto", "lazy")
        check(0, "tiled", "lazy")
        check(4096, "legacy", "legacy")
        cfg["maps"]["load_dyn_cloud"] = True
        check(4096, "auto", "legacy")
        with self.assertRaises(ValueError):
            check(4096, "resident", "resident")

if __name__ == "__main__":
    unittest.main()

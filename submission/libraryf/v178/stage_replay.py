#!/usr/bin/env python3
"""Rebuild the local v1.78 recording-only adapter using the pinned v1.73 tools."""
import argparse
from hashlib import sha256
from pathlib import Path

HERE = Path(__file__).resolve().parent
PREV = HERE.parent / "v173"
PREV_HASH = "7b5822094eb77e5ba6c4c3a0dca78959f006af42c72aae6b2c80911714f36814"
CURRENT_HASH = "9f6ab884532cb80b716f6d9c0453572d4bd023ec842e84cf36736300cbea4d29"
TOOLS = """bench.sh replay.sh prepare.py qualification.py inspect_replay.py measure.py
watch_pose.py timing.py timebase.py cpu_sample.py deploy.py check_qualification.py
maps.py global_init.py stair.py prefetch.py score.py outage.py cloud.cc tables.py""".split()


def build(out):
    root = HERE.parents[2]
    for src, expected in [(PREV, PREV_HASH), (HERE, CURRENT_HASH)]:
        if sha256((src / "runtime.sha256").read_bytes()).hexdigest() != expected:
            raise SystemExit(f"Wrong runtime manifest in {src}. Use LF line endings.")
    manifest = (HERE / "runtime.sha256").read_bytes()
    for line in manifest.decode().splitlines():
        expected, path = line.split("  ", 1)
        if sha256((root / path).read_bytes()).hexdigest() != expected:
            raise SystemExit(f"Runtime source mismatch in {path}")
    out.mkdir(parents=True, exist_ok=False)
    (out / "runtime.sha256").write_bytes(manifest)
    (out / "masks.json.gz").write_bytes((PREV / "masks.json.gz").read_bytes())
    for name in TOOLS:
        text = (PREV / name).read_text(encoding="utf-8")
        text = text.replace(PREV_HASH, CURRENT_HASH).replace("v1.73.0-rc1", "v1.78.0-rc1")
        (out / name).write_bytes(text.encode())
    print(f"Staged {out} for v1.78.0-rc1. Rebuild the binary from this source before replay.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="Fresh directory, outside the source tree")
    build(parser.parse_args().out.resolve())

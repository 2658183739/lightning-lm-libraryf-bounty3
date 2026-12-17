"""Detect a mixed host/target install before loading its overlay or running ldd."""
from pathlib import Path
import os
import platform
import re
import struct
import subprocess
import sys

MACHINES = {"x86_64": 62, "amd64": 62, "aarch64": 183, "arm64": 183}
HEADER = struct.Struct("<16sHHIQQQIHHHHHH")


def verify(path, host, library=False):
    machine = MACHINES.get(host.lower())
    if machine is None:
        raise ValueError(f"Unsupported host {host}. Expected a 64-bit x86 or ARM host.")
    with Path(path).open("rb") as f:
        raw = f.read(HEADER.size)
    if len(raw) != HEADER.size or raw[:7] != b"\x7fELF\x02\x01\x01":
        raise ValueError(f"{path}: expected a complete little-endian ELF64 header")
    _, kind, target, version, _, _, _, _, size, *_ = HEADER.unpack(raw)
    if version != 1 or size != HEADER.size or kind not in ((3,) if library else (2, 3)):
        raise ValueError(f"{path}: invalid executable or shared object header")
    if target != machine:
        raise ValueError(f"{path}: ELF machine {target} does not match {host} ({machine})")


def check_target(host, target):
    if host.lower() not in MACHINES or MACHINES.get(target.lower()) != MACHINES[host.lower()]:
        raise ValueError(f"Requested native target {target} does not match host {host}")


def verify_install(root, host):
    root = Path(root)
    lib = root / "install/lightning/lib"
    verify(lib / "liblightning.libs.so", host, library=True)
    for mode in ("online", "offline"):
        for app in ("slam", "loc"):
            name = f"run_{app}_{mode}"
            verify(root / "bin" / name, host)
            installed = lib / "lightning" / name
            if installed.exists() or installed.is_symlink():
                verify(installed, host)
    # Also catch a stale rosidl/Python extension before importing the overlay.
    for path in sorted(lib.rglob("*.so*")) + sorted((root / ".deps/lib").glob("*.so*")):
        if path.name.endswith(".so") or ".so." in path.name:
            verify(path, host, library=True)


def check_tbb(linked, strict):
    if strict not in ("0", "1"):
        raise ValueError("Set LIBRARYF_STRICT_TBB to 0 or 1")
    versions = sorted(set(re.findall(r"(?m)^\s*libtbb\.so\.(\d+)\b", linked)), key=int)
    if len(versions) > 1:
        message = "Multiple TBB ABI versions loaded (%s). Check target OpenCV, VTK and TBB dependencies." % (
            ", ".join(versions))
        if strict == "1":
            raise ValueError(message)
        return message
    return None


def tbb_callers(dynamic):
    """List direct DT_NEEDED edges only. SONAME is not a dependency."""
    caller = None
    edges = set()
    for line in dynamic.splitlines():
        if line.startswith("File: "):
            caller = line[6:].strip()
        if caller and "(NEEDED)" in line:
            needed = re.search(r"\[(libtbb\.so\.\d+)\]", line)
            if needed:
                edges.add((needed[1], caller))
    return sorted(edges)


def explain_conflict(binary, linked):
    paths = sorted(set(re.findall(r"(?m)=> (/[^\n]+?) \(0x[0-9a-fA-F]+\)", linked)))
    if not paths:
        return
    try:
        result = subprocess.run(["readelf", "-dW", "--", binary] + paths, timeout=15,
                                env=dict(os.environ, LC_ALL="C"), text=True, errors="replace",
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    except (OSError, subprocess.TimeoutExpired):
        print("Unable to inspect TBB dependencies with readelf.", file=sys.stderr)
        return
    for lib, caller in tbb_callers(result.stdout):
        print(f"DT_NEEDED: {caller} -> {lib}", file=sys.stderr)


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--runtime":
        try:
            linked = sys.stdin.read()
            strict = os.environ.get("LIBRARYF_STRICT_TBB", "0")
            if strict == "1" and check_tbb(linked, "0"):
                explain_conflict(sys.argv[2], linked)
            warning = check_tbb(linked, strict)
        except ValueError as exc:
            sys.exit(f"{sys.argv[2]}: {exc}")
        if warning:
            print(f"WARNING: {sys.argv[2]}: {warning}", file=sys.stderr)
        return
    host = platform.machine()
    if sys.argv[1:] not in ([], ["--host-only"]):
        sys.exit("Usage: libraryf_elf.py [--host-only | --runtime FILE]")
    try:
        check_target(host, os.environ.get("LIBRARYF_TARGET_ARCH", host))
        if not sys.argv[1:]:
            verify_install(".", host)
    except (OSError, ValueError) as exc:
        sys.exit(f"{exc}. Build in a clean checkout on the target machine.")
    print(f"OK: native {host} target" + (" and installed ELF headers." if not sys.argv[1:] else "."))


if __name__ == "__main__":
    main()

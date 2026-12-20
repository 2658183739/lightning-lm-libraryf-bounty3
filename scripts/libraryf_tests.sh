#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."

init_test_source() {
cat <<'INIT_TEST'
#include "core/localization/initialization_window.h"
#include "core/localization/proposal_budget.h"
#include <cassert>
#include <iostream>
using namespace lightning;
SE3 at(double x, double deg = 0) {
    return SE3(SO3::exp(Vec3d(0, 0, deg * M_PI / 180)), Vec3d(x, 0, 0));
}
int main() {
    using loc::AbstainOnProbe;
    assert(AbstainOnProbe(false, 2, true, true, .9, .9));
    assert(AbstainOnProbe(false, 4, false, false, .9, .81));
    assert(!AbstainOnProbe(true, 2, true, true, .9, .9));
    assert(!AbstainOnProbe(true, 5, false, false, .9, .81));
    assert(!AbstainOnProbe(false, 3, false, false, .9, .81));
    assert(!AbstainOnProbe(false, 4, false, false, .9, .86));
    assert(!AbstainOnProbe(false, 4, true, false, .9, .81));
    assert(!AbstainOnProbe(false, 4, false, false, .9, NAN));
    using loc::CanShortlist;
    assert(CanShortlist(false, 2, .9, 2.5, 2., .75));
    assert(!CanShortlist(true, 2, .9, 2.5, 2., .75));  // deciding view
    assert(!CanShortlist(false, 1, .9, 2.5, 0., .75));
    assert(!CanShortlist(false, 2, .79, 2.5, 2., .70));
    assert(!CanShortlist(false, 2, .9, 0., 2., .75));
    assert(!CanShortlist(false, 2, .9, 2.5, 2.125, .75));
    assert(!CanShortlist(false, 2, .9, 2.5, 2., .86));
    assert(!CanShortlist(false, 2, .9, 2.5, 2., NAN));
    loc::InitializationWindow w;
    for(int i=0;i<3;++i) w.Observe(i,i+.3,at(2*i),at(2*i+35));
    assert(w.Count()==3 && w.Predict(at(7)).translation().x()==42.);
    w.Reset();
    for(int i=0;i<3;++i) w.Observe(i,i,at(0),at(.6*i));
    assert(w.Count()==1);
    w.Reset();
    for(int i=0;i<3;++i) w.Observe(i,i,at(0),at(0,6*i));
    assert(w.Count()==1);
    w.Observe(2,2,at(0),at(0)); assert(!w.Count());
    w.Observe(8,8,at(0),at(0)); w.Observe(7,7,at(0),at(0)); assert(!w.Count());
    w.Observe(3,8,at(0),at(0)); assert(!w.Count());
    w.Observe(10,9,at(0),at(0)); assert(!w.Count());
    w.Observe(10,10,at(0),at(NAN)); assert(!w.Count());
    w.Observe(12,12,at(0),at(0)); w.Observe(19,19,at(0),at(0)); assert(w.Count()==1);
    w.Observe(20,20,at(0),at(1)); assert(w.Count()==1);
    w.Observe(21,21,at(0),at(.35)); w.Observe(22,22,at(0),at(1.4)); assert(w.Count()==1);
    w.Reset();
    w.Observe(1,1,at(0),at(0)); w.Observe(3,3,at(0),at(0));
    w.Observe(4.9,5.1,at(0),at(0)); assert(w.Count()==1);
    w.Observe(6,6,at(0),at(0)); w.Observe(8,8.9,at(0),at(0)); assert(w.Count()==3);
    w.Reset();
    w.Observe(0,0,at(0),at(0),true);
    assert(!w.EarlyThirdView());
    w.Observe(.4,.5,at(1),at(1.2),true);
    assert(w.EarlyThirdView());
    w.Observe(.6,.7,at(2),at(2.4),true);
    assert(w.Count()==3 && !w.EarlyThirdView());
    const auto first=w.Anchor(at(3)), last=w.Predict(at(3));
    assert(w.ConsistentFit(first,last,at(3.2)));
    assert(!w.ConsistentFit(first,last,at(4.1)));
    assert(!w.ConsistentFit(first,last,at(2.2)));
    assert(!w.ConsistentFit(first,last,at(3,11)));
    assert(!w.ConsistentFit(first,last,at(NAN)));
    w.Reset();
    w.Observe(0,0,at(0),at(0),false);
    w.Observe(.4,.5,at(0),at(0),true);
    assert(!w.EarlyThirdView());
    w.Observe(.6,.7,at(0),at(2),true);
    assert(w.Count()==1 && !w.EarlyThirdView());
    std::cout<<"PASS motion, chained drift, time, nonfinite and boundary votes\n";
}
INIT_TEST
}

if [[ ${1:-} == --arm-smoke ]]; then
    shift
    # Component test for unpacked Ubuntu ARM64 packages on a Linux workstation.
    # No ROS, root, package installation or dynamic loader configuration needed.
    set -euo pipefail
    if (( $# != 2 )); then
        echo "Usage: bash scripts/libraryf_tests.sh --arm-smoke CROSS_SYSROOT TBB_PACKAGE_ROOT" >&2
        exit 2
    fi
    sys=$(realpath "$1")
    target=$(realpath "$2")
    lib="$target/usr/lib/aarch64-linux-gnu"
    runtime="$sys/usr/aarch64-linux-gnu"
    [[ -e "$target/usr/include/tbb/parallel_for.h" && -e "$lib/libtbb.so" &&
       -f "$runtime/lib/ld-linux-aarch64.so.1" ]] || {
        echo "Expected ARM64 cross libc, TBB headers and the matching libtbb-dev + runtime packages." >&2
        exit 2
    }
    export PATH="$sys/usr/bin:$PATH"
    export LD_LIBRARY_PATH="$sys/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export LC_ALL=C
    tmp=$(mktemp -d)
    trap 'rm -f -- "$tmp/probe" "$tmp/init"; rmdir -- "$tmp"' EXIT
    cxx=("${ARM_CXX:-aarch64-linux-gnu-g++}" --sysroot="$sys" -std=c++17 -O2 -UNDEBUG -Isrc)
    "${cxx[@]}" -I"$target/usr/include/aarch64-linux-gnu" -I"$target/usr/include" \
        scripts/libraryf_target.cc -L"$lib" -Wl,-rpath-link,"$lib" -ltbb -pthread -o "$tmp/probe"
    readelf -h "$tmp/probe" | grep 'Machine:.*AArch64'
    soname=$(readelf -d "$tmp/probe" | sed -n 's/.*(NEEDED).*\[\(libtbb\.so\.[0-9]*\)\].*/\1/p')
    [[ "$soname" =~ ^libtbb\.so\.[0-9]+$ && "$lib/$soname" -ef "$lib/libtbb.so" ]]
    echo "ARM64 runtime: $soname"
    timeout -k 2 60 qemu-aarch64 -L "$runtime" -E LD_BIND_NOW=1 \
        -E LD_LIBRARY_PATH="$lib:$target/lib/aarch64-linux-gnu" "$tmp/probe"
    "${cxx[@]}" -static -Ithirdparty -I"${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}" \
        -x c++ -o "$tmp/init" - < <(init_test_source)
    readelf -h "$tmp/init" | grep 'Machine:.*AArch64'
    timeout -k 2 60 qemu-aarch64 "$tmp/init"
    exit 0
fi

for script in scripts/*.{bash,sh}; do bash -n "$script"; done
python3 -m compileall -q scripts
python3 scripts/test_libraryf_runtime.py
python3 scripts/test_libraryf_elf.py
python3 scripts/test_libraryf_sensors.py
python3 scripts/test_libraryf_player_profile.py
python3 scripts/test_libraryf_motion.py
python3 scripts/test_libraryf_health.py
python3 - <<'PY'
import tempfile
from pathlib import Path
from scripts.libraryf_ready import reader_epoch
with tempfile.TemporaryDirectory() as tmp:
    marker = Path(tmp) / 'readers.ready'
    assert reader_epoch(marker) is None
    for text in ('matched', '1', '5 4', '0 1', '7 1000000001', '7 499999999', '1 2 3'):
        marker.write_text(text)
        assert reader_epoch(marker, 1000000000) is None
    marker.write_text('7 500000000')
    assert reader_epoch(marker, 1000000000) == 7
    marker.write_text('9 999999999')
    assert reader_epoch(marker, 1000000000) == 9
PY
tmp=$(mktemp -d)
trap 'rm -f "$tmp/test" "$tmp/init" "$tmp/timer" "$tmp/times.csv" "$tmp/continuity"; rmdir "$tmp"' EXIT
g++ -std=c++17 -O2 -UNDEBUG -Isrc scripts/test_libraryf_timer.cc src/utils/timer.cc -pthread -lglog -o "$tmp/timer"
timeout 30 "$tmp/timer" "$tmp/times.csv"
echo "PASS concurrent and nested timers, resets and rolling limit"
g++ -std=c++17 -Wall -Wextra -Werror -I src -x c++ -o "$tmp/test" - <<'CPP'
#include "utils/preview_budget.h"
#include "core/lio/scan_budget.h"
#include <cassert>
#include <vector>
int main() {
    using namespace lightning::sampling;
    const auto passage = [](size_t i) { return (i >= 4 && i <= 8) || i == 16; };
    assert(LastPassage(0, passage) == 0 && LastPassage(1, passage) == 0);
    assert(LastPassage(5, passage) == 0 && LastPassage(20, passage) == 8);
    assert(LastPassage(12, [](size_t i) { return i == 3 || i == 7; }) == 0);
    assert(StartingChord(.05, 2., .09) && !StartingChord(.05, 2., .08));
    assert(!StartingChord(.04, 5., .5) && !StartingChord(.4, .29, 1.));
    assert(!StartingChord(.1, -1., .2) && !StartingChord(.1, 5., 0.));
    assert(TurningChord(.8, .12) && !TurningChord(.2, .55));
    assert(!TurningChord(.7, .05) && !TurningChord(1.8, .02));
    assert(!Reapproached(0, 20, [](size_t i) { return 2. * i; }));
    assert(Reapproached(0, 20, [](size_t i) { return i <= 12 ? 2. * i : 48. - 2. * i; }));
    assert(Reapproached(0, 20, [](size_t) { return 4.; }));
    assert(!Reapproached(0, 20, [](size_t) { return std::nan(""); }));
    constexpr size_t m = 1024 * 1024;
    assert(Pressure(0, 0, 12*m) == 1 && Pressure(1, 550, 0) == 2);
    assert(Pressure(2, 0, 16*m) == 2 && Pressure(2, 100, 5*m) == 1);
    assert(Pressure(1, 80, 0) == 1 && Pressure(1, 79, 4*m-1) == 0);
    assert(Stride(6, 0, 100000) == 6 && Stride(6, 2, 5000) == 6);
    assert(Stride(6, 1, 100000) == 29 && Stride(6, 2, 100000) == 57);
    struct Point { double x, y, z; };
    std::vector<Point> cloud;
    for (int i = -180; i <= 180; ++i) cloud.push_back({i * .08, 1.6, 0});
    assert(!ParallelWalls(cloud));
    for (int i = -180; i <= 180; ++i) cloud.push_back({i * .08, -1.8, 0});
    assert(ParallelWalls(cloud));
    for (auto& p : cloud) std::swap(p.x, p.y);
    assert(ParallelWalls(cloud));
    cloud.resize(200);
    assert(!ParallelWalls(cloud));
    int quiet = 0;
    assert(StablePressure(0, 127, 6*m-1, quiet, true) == 0);
    assert(StablePressure(0, 0, 6*m, quiet, true) == 1);
    assert(StablePressure(0, 128, 0, quiet, true) == 1);
    assert(StablePressure(0, 240, 0, quiet, true) == 1);
    for (int i = 0; i < 5; ++i) assert(StablePressure(1, 0, 0, quiet, true) == 1);
    assert(StablePressure(1, 80, 0, quiet, true) == 1 && quiet == 0);
    for (int i = 0; i < 5; ++i) assert(StablePressure(1, 0, 0, quiet, true) == 1);
    assert(StablePressure(1, 0, 0, quiet, true) == 0);
    assert(StablePressure(1, 0, 32*m, quiet, true) == 2);
    assert(StablePressure(2, 100, 0, quiet, true) == 2);
    assert(StablePressure(2, 100, 0, quiet, true) == 2);
    assert(StablePressure(2, 100, 0, quiet, true) == 1);
    assert(StablePressure(2, 900, 0, quiet, false) == 0 && quiet == 0);
    StartupSupport s;
    assert(!s.Update(1900, false) && !s.Update(2048, false));
    assert(!s.Update(511, true) && !s.Update(512, false));
    assert(s.Update(2047, false) && !s.walls);
    assert(!s.Update(4000, true) && s.sparse == 2 && !s.walls);
    StartupSupport walled;
    assert(!walled.Update(4000, true) && walled.Update(4000, true) && !walled.sparse);
    assert(!walled.Update(1900, false) && walled.walls == 2);
    WallTracker w;
    assert(!w.Update(true) && !w.Update(true) && !w.Update(false));
    assert(!w.Update(true) && !w.Update(true) && w.Update(true) && w.active);
    for (int i = 0; i < 7; ++i) assert(!w.Update(false) && w.active);
    assert(!w.Update(true));
    for (int i = 0; i < 7; ++i) assert(!w.Update(false));
    assert(w.Update(false) && !w.active);
    lightning::PreviewBudget b;
    assert(b.AllowScan(99, 0));
    for (int i = 1; i <= 10; ++i) assert(b.AllowScan(100, 0) == (i % 5 == 0));
    for (int i = 0; i < 4; ++i) assert(!b.AllowScan(0, 0));
    assert(b.limited);
    assert(b.AllowScan(0, 0) && !b.limited);
    assert(!b.AllowScan(0, 16 * 1024 * 1024));
    assert(b.peak_messages == 100 && b.peak_bytes == 16 * 1024 * 1024);
}
CPP
"$tmp/test"
echo "Preview, localization and wall sampling tests passed"
"${CXX:-c++}" -std=c++17 -O2 -UNDEBUG -Isrc -Ithirdparty $(pkg-config --cflags eigen3) \
  -x c++ -o "$tmp/init" - < <(init_test_source)
"$tmp/init"
"${CXX:-c++}" -std=c++17 -O2 -UNDEBUG -Isrc -Ithirdparty $(pkg-config --cflags eigen3) \
  scripts/libraryf_full_lio/test_continuity.cc -o "$tmp/continuity"
"$tmp/continuity"

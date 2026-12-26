"""Build separate, instrumented Linux replay libraries. Never replace installed SLAM binaries."""
from pathlib import Path
import shlex, subprocess as sp, sys, os
if len(sys.argv)!=2 or not __debug__:raise SystemExit("From a built source tree: python3 panel_build.py NEW_TMP_DIR")
base=repo=Path.cwd().resolve()
tmp=Path(sys.argv[1]).resolve()
if any(c.isspace() for c in str(base)+str(tmp)):raise SystemExit("Use Linux paths without spaces")
os.chdir(base/'build/lightning/src')
tmp.mkdir(parents=True)
units='CMakeFiles/lightning.libs.dir'
def build(rel,where,source,inc=''):
    f=where/Path(rel).name
    f.write_text(source)
    obj=f.with_suffix('.o')
    mk=f.with_suffix('.mk')
    mk.write_text(f'include {units}/flags.make\nall:\n\t/usr/bin/c++ $(CXX_DEFINES) {inc} $(CXX_INCLUDES) $(CXX_FLAGS) -I{(base/"src"/rel).parent} -c {f} -o {obj}\n')
    sp.run(['make','-s','-f',str(mk),'all'],check=True)
reader='wrapper/bag_io.cc'
mapping='core/lio/laser_mapping.cc'
harness=(base/'src'/reader).read_text().replace('#include "bag_io.h"','#include "bag_io.h"\n#include <fstream>').replace(
    'while (reader.has_next()) {','''std::ifstream seq(std::getenv("LF_SCREEN_SEQUENCE"));
    int64_t stamp;
    int mode;
    while (reader.has_next()) {''').replace('auto iter = process_func_', '''CHECK(seq >> stamp >> mode);
        CHECK_EQ(stamp, msg->time_stamp);
        if (mode == -1) break;
        if (mode == 0) continue;
        auto iter = process_func_''')
assert harness.count('CHECK_EQ(stamp, msg->time_stamp)')==1
build(reader,tmp,harness)
src=(repo/'src'/mapping).read_text()
for tag in ('natural','fault'):
    w=tmp/tag
    w.mkdir()
    if tag=='fault':
        for mark in ('archived + int(!pending_scans_.empty())', 'if (past.timestamp_ >= witness_.since) return;', 'auto peaks = place165::Search'):
            assert src.count(mark)==1,mark
        src=src.replace('archived + int(!pending_scans_.empty())','archived + int(!pending_scans_.empty() && !std::getenv("LF_PAST"))')
        src=src.replace('if (past.timestamp_ >= witness_.since) return;', 'if (past.timestamp_ >= witness_.since || (std::getenv("LF_PAST") && i == archived)) return;')
        src=src.replace('auto peaks = place165::Search', 'if (std::getenv("LF_COLD")) seed.id=-1; auto peaks = place165::Search')
        src=src.replace('i == archived)) return;', '(i == archived || (std::getenv("LF_DEEP") && past.timestamp_ > witness_.since-5.)))) return;')
        marker='    const auto previous = state_point_;'
        assert src.count(marker)==1
        src=src.replace(marker,'''    static bool injected=false;
    if(!injected && std::getenv("LF_FAIL_TIME") && lidar_end_time_-first_lidar_time_>std::atof(std::getenv("LF_FAIL_TIME"))){
        injected=true;
        auto seeded=kf_.GetX();
        const double sign=std::atof(std::getenv("LF_FAIL_SIGN"));
        const auto yaw=Sophus::SO3d::exp(Vec3d(0.,0.,1.35*sign));
        auto lost=[&](auto& s){
            s.pos_+=Vec3d(24.*sign,-19.,3.5*sign);
            s.rot_=yaw*s.rot_;
            s.vel_=yaw*s.vel_;
        };
        lost(seeded); lost(state_point_); kf_.ChangeX(seeded);
        LOG(INFO)<<"GapInject "<<std::setprecision(16)<<lidar_end_time_<<" "<<sign;
    }
'''+marker)
        assert src.count('LF_DEEP')==1
        build(mapping,w,src)
    else:
        (w/'laser_mapping.cc').write_text(src)
    cmd=shlex.split(Path(units+'/link.txt').read_text())
    if tag=="fault":cmd[cmd.index(units+'/'+mapping+'.o')]=str(w/'laser_mapping.o')
    cmd[cmd.index(units+'/'+reader+'.o')]=str(tmp/'bag_io.o')
    cmd[cmd.index('-o')+1]=str(w/'liblightning.libs.so')
    sp.run(cmd,check=True)
    print(tag,'ready',flush=True)

"""Build separate, instrumented Linux replay libraries. Never replace installed SLAM binaries."""
from pathlib import Path
import shlex, subprocess as sp, sys, os
import shutil
if len(sys.argv)!=2 or not __debug__:
    raise SystemExit("Run from a built, sourced project: python3 -B panel_build.py NEW_DIRECTORY")
base=repo=Path.cwd().resolve()
tmp=out=Path(sys.argv[1]).resolve()
if any(c.isspace() for c in str(tmp)+str(base)):
    raise ValueError("Use build and output paths without whitespace")
out.mkdir(parents=True,exist_ok=False)
os.chdir(base/'build/lightning/src')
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
objdir=tmp/'mcache'
objdir.mkdir(exist_ok=True)
if not (objdir/'bag_io.o').exists():build(reader,objdir,harness)
for header in (repo/'src/core/lio').glob('*.h'):shutil.copyfile(header,out/header.name)
def cached(rel,where,code):
    build(rel,where,code,f'-I{where}')
    return where/Path(rel).with_suffix('.o').name
rfile='core/lio/relock.cc'
robj = None
if (repo/'src'/rfile).exists():
    code = (repo/'src'/rfile).read_text()
    # Apply the same keyframe exclusion to the position-free branch.
    # Keep IVox access intact on both sides, as in the original tests.
    cutoff = 'const int count = int(all_keyframes_.size());'
    assert code.count(cutoff) == 1
    code = code.replace(cutoff, '''
        int count = int(all_keyframes_.size());
        if (std::getenv("LF_DEEP")) {
            while (count > 0 && all_keyframes_[count - 1]->GetState().timestamp_ > r.since - 5.) --count;
        }''')
    robj = cached(rfile, out, code)

src=(repo/'src'/mapping).read_text()
marker="    const bool bridged = field" if robj else "    if (span > 5. && span < 8."
assert src.count(marker)==1
src=src.replace(marker,'''    if(span>.85) {
        const auto prior=kf_.GetX();
        LOG(INFO)<<"GapPrior "<<std::setprecision(16)<<lidar_end_time_<<" "<<span<<" "<<measures_.imu_.size()<<" "
                 <<(measures_.imu_.empty()?0.:measures_.imu_.front()->timestamp-previous.timestamp_)<<" "
                 <<(measures_.imu_.empty()?0.:lidar_end_time_-measures_.imu_.back()->timestamp)<<" "<<previous.pos_.transpose()<<" "
                 <<previous.vel_.transpose()<<" "<<prior.pos_.transpose()<<" "<<prior.vel_.transpose()<<" "
                 <<(prior.rot_*previous.rot_.inverse()).log().transpose()<<" "<<p_imu_->Coasted();
    }
'''+marker)
src=src.replace('Timer::Evaluate([&, this]() { MapIncremental(); }', '''if ((std::getenv("LF_AUDIT_SINCE") && lidar_end_time_-first_lidar_time_>std::atof(std::getenv("LF_AUDIT_SINCE"))-1.) || silence>.85 || protect || (witness_.last_safe>0. && lidar_end_time_-witness_.last_safe<.25))
            LOG(INFO)<<"GapWrite "<<std::setprecision(16)<<lidar_end_time_<<" "<<protect<<" "<<match_fraction<<" "<<history_jump<<" "<<state_point_.pos_.transpose();
        Timer::Evaluate([&, this]() { MapIncremental(); }''')
marker="    coast_rate_time_ = lidar_end_time_;"
assert src.count(marker)==1
src=src.replace(marker,'''    if(protect || silence>.85) LOG(INFO)<<"GapAudit "<<std::setprecision(16)<<lidar_end_time_<<" "<<protect<<" "<<match_fraction<<" "<<coverage<<" "<<history_jump<<" "<<state_point_.pos_.transpose();
'''+marker)
assert src.count('GapWrite ')==1
for tag in ('natural','fault'):
    w=out/tag
    w.mkdir(exist_ok=True)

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
    if(!injected && (!std::getenv("LF_TEST_OFFSET") || std::string(std::getenv("LF_TEST_OFFSET"))=="predict") && std::getenv("LF_FAIL_TIME") && lidar_end_time_-first_lidar_time_>std::atof(std::getenv("LF_FAIL_TIME"))){
        injected=true;
        auto seeded=kf_.GetX();
        const double sign=std::atof(std::getenv("LF_FAIL_SIGN"));
        const auto yaw=Sophus::SO3d::exp(Vec3d(0.,0.,1.35*sign));
        auto lost=[&](auto& s){
            s.pos_+=Vec3d(24.*sign,-19.,3.5*sign);
            s.rot_=yaw*s.rot_;
            s.vel_=yaw*s.vel_;
        };
        lost(seeded); if(!std::getenv("LF_TEST_OFFSET")) lost(state_point_); kf_.ChangeX(seeded);
        LOG(INFO)<<"GapInject "<<std::setprecision(16)<<lidar_end_time_<<" "<<sign;
    }
'''+marker)
        marker='    const double match_fraction ='
        assert src.count(marker)==1
        src=src.replace(marker,'''    if (std::getenv("LF_TEST_OFFSET") && std::getenv("LF_FAIL_TIME")) {
        static double first_bad = -1.;
        const std::string mode = std::getenv("LF_TEST_OFFSET");
        const double sign = std::atof(std::getenv("LF_FAIL_SIGN"));
        const bool bias = mode == "bias", block = mode=="block";
        if (mode!="predict" && lidar_end_time_-first_lidar_time_>std::atof(std::getenv("LF_FAIL_TIME")) &&
            (first_bad<0. || block || (bias && lidar_end_time_-first_bad<1.3))) {
            if (first_bad<0.) {
                first_bad=lidar_end_time_;
                LOG(INFO)<<"GapInject "<<std::setprecision(16)<<lidar_end_time_<<" "<<sign;
            }
            const double stride = block ? 4. : bias ? .14 : mode=="large" ? 6. : .72;
            const auto yaw=Sophus::SO3d::exp(Vec3d(0.,0.,(block ? .4 : bias ? .022 : mode=="large" ? .0 : .14)*sign));
            state_point_.pos_ += Vec3d(stride*sign,-.45*stride,.18*stride*sign);
            state_point_.rot_ = yaw*state_point_.rot_;
            state_point_.vel_ = yaw*state_point_.vel_;
            kf_.ChangeX(state_point_);
            LOG(INFO)<<"GapOffset "<<std::setprecision(16)<<lidar_end_time_<<" "<<state_point_.pos_.transpose();
        }
    }
'''+marker)
        assert src.count('LF_DEEP')==1
    for header in (repo/'src/core/lio').glob('*.h'):
        shutil.copyfile(header,w/header.name)
    for rel in ('core/lio/history162.h','core/ivox3d/ivox3d.h'):
        (w/rel).parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(repo/'src'/rel,w/rel)
    (w/'laser_mapping.cc').write_text(src)
    mobj=cached(mapping,w,src)
    cmd=shlex.split(Path(units+'/link.txt').read_text())
    cmd[cmd.index(units+'/'+mapping+'.o')]=str(mobj)
    cmd[cmd.index(units+'/'+reader+'.o')]=str(objdir/'bag_io.o')
    if robj:cmd[cmd.index(units+'/'+rfile+'.o')]=str(robj)
    cmd[cmd.index('-o')+1]=str(w/'liblightning.libs.so')
    sp.run(cmd,check=True)
    print(tag,'ready',flush=True)

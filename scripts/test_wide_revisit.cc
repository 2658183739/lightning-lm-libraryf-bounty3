// Synthetic geometry only. Nonzero true separation, no closing constraint.
#include "common/keyframe.h"
#include "core/loop_closing/revisit_support.h"
#include <cassert>
#include <algorithm>
#include <random>
namespace lightning {
bool WideRevisit(const std::vector<Keyframe::Ptr>&, std::vector<SE3>&);
}
using namespace lightning;

static void CheckRevisitSupport() {
    using namespace revisit_support;
    assert(!HasBothSurfaces(0, 100));
    assert(!HasBothSurfaces(100, 0));
    assert(!HasBothSurfaces(7, 33));
    assert(HasBothSurfaces(8, 32));
}

int main() {
    CheckRevisitSupport();
    std::mt19937 gen(12345);
    std::uniform_real_distribution<double> xy(-14.,14.), z(.5,5.);
    const Vec3d separation(2.,-1.,.08);
    CloudPtr a(new PointCloudType), b(new PointCloudType), empty(new PointCloudType);
    for (int i=0; i<140; ++i) {
        const double u=xy(gen),v=xy(gen);
        for (int j=0;j<12;++j) {
            Vec3d q(u,v,z(gen));
            if (q.norm()<4. || (q-separation).norm()<4.) continue;
            PointType p{};
            p.getVector3fMap()=q.cast<float>();
            a->push_back(p);
            p.getVector3fMap()=(q-separation).cast<float>();
            b->push_back(p);
        }
    }
    for (int test=0;test<6;++test) {
        std::vector<Keyframe::Ptr> frames;
        for (int i=0;i<=100;++i) {
            NavState state;
            state.pos_=Vec3d::Zero();
            auto cloud=a;
            if (i>9 && i<91) {
                const double t=(i-10)*6.283185307/80;
                state.pos_=Vec3d(48.*std::sin(t),48.*(1.-std::cos(t)),0.);
                cloud=empty;
            } else if (i>=91) {
                state.pos_=separation;
                if (test!=1) state.pos_+=Vec3d(4.,-5.,3.);
                cloud=(test==2 && i%2) || test==3 ? empty : b;
            }
            state.timestamp_=i;
            if (test>=4 && i>=51) {
                // Same late heading error with and without a mid-path IMU outage.
                state.rot_=SO3::exp(Vec3d(0.,0.,.18));
            }
            frames.push_back(std::make_shared<Keyframe>(i,cloud,state));
            if (test==5) frames.back()->imu_coast_seconds_=std::clamp(i-40,0,20);

        }
        std::vector<SE3> result;
        bool accepted=WideRevisit(frames,result);
        assert(accepted==(test==0 || test>=4));
        if (!accepted) { assert(result.empty()); continue; }
        if (test>=4) {
            // Endpoint matches the measured displacement even with an angular offset.
            assert(std::abs(result.back().so3().log().z())<.02);
        }
        assert(result.size()==frames.size());
        assert(result.front().translation().norm()<1.e-8);
        assert((result.back().translation()-separation).norm()<.1);
        assert((result.back().translation()-result[91].translation()).norm()<1.e-8);
        assert((frames.back()->GetOptPose().translation()-separation).norm()>5.);
    }
}


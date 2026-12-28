#include "core/lio/gravity_odometry.h"
#include <cassert>
#include <limits>

using namespace lightning;

int main() {
    using Frame = GravityOdometry;
    const Vec3d zero = Vec3d::Zero(), z = Vec3d::UnitZ(), x = Vec3d::UnitX();
    const Vec3d p(32., 0., 2.);
    Frame g;
    assert(g.Update(1., zero, SO3(), -9.81*z, zero, true));
    g.Hold(26.);
    assert(g.stamp == 1. && !g.refreshed && g.position.isZero());
    const Frame::Anchor a{p, 32.*x, z}, b{p+x,33.*x,z};
    assert(Frame::Witness({},p) < 0);
    assert(Frame::Witness({a,a},p) < 0);
    assert(Frame::Witness({a,b},zero) < 0);
    auto bad = b;
    bad.up = (z + .05*x).normalized();
    assert(Frame::Witness({a,bad},p) < 0);
    bad = b;
    bad.position.z() += .4;
    assert(Frame::Witness({a,bad},p) < 0);
    bad.up.x() = std::numeric_limits<double>::quiet_NaN();
    assert(Frame::Witness({bad,b},p) < 0);
    assert(!g.Update(27.,p,SO3(),-9.81*z,zero,true,&bad));
    assert(Frame::Witness({a,b},p) == 0);
    assert(!g.Update(26.,p,SO3(),-9.81*z,zero,true,&a));
    assert(g.stamp == 1. && g.position.isZero());
    assert(g.Update(27.,p,SO3(),-9.81*z,zero,true,&a));
    assert(g.position.isApprox(a.position));
    assert(g.Update(28.,p+z,SO3(),-9.81*z,zero,true));
    assert(g.position.isApprox(a.position+z));  // preserve real vertical motion
}

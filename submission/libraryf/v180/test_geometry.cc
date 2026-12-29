// Synthetic checks of the very same private functions compiled in the runtime.
// Build as a standalone test with the project flags, never into the library.
#include "core/loop_closing/wide_revisit.cc"
#include <cassert>
#include <random>

namespace lightning {
void CheckBoundedSearch() {
    Tree tree;
    int id = -1;
    float d = -1.f;
    CloudPtr cloud(new PointCloudType);
    tree.setInputCloud(cloud);
    const auto zero = Point(Vec3d::Zero());
    assert(!tree.nearest(zero, 1., id, d));
    cloud->push_back(Point(Vec3d(1, 0, 0)));
    tree.setInputCloud(cloud);
    assert(tree.nearest(zero, 1., id, d) && id==0 && d==1.f);
    assert(!tree.nearest(zero, .9999, id, d));
    auto bad = zero;
    bad.x = std::numeric_limits<float>::quiet_NaN();
    assert(!tree.nearest(bad, 1., id, d));

    std::mt19937 engine(83);
    std::uniform_real_distribution<float> coord(-4.f,4.f);
    auto point = [&]() {
        PointType p{};
        p.x=coord(engine); p.y=coord(engine); p.z=coord(engine);
        return p;
    };
    for (int i=0;i<1500;++i) cloud->push_back(point());
    tree.setInputCloud(cloud);
    for (double r : {1.6,.85,.48,.32}) {
        int hits=0;
        for (int i=0;i<1200;++i) {
            auto p=point();
            float best=std::numeric_limits<float>::infinity();
            for (const auto& q : *cloud) {
                const float x=p.x-q.x,y=p.y-q.y,z=p.z-q.z;
                best=std::min(best,x*x+y*y+z*z);
            }
            const bool ok=tree.nearest(p,r*r,id,d);
            assert(ok==(best<=r*r));
            if (ok) {
                ++hits;
                assert(id>=0 && size_t(id)<cloud->size());
                assert(std::abs(d-best)<2e-6);
                assert(std::abs((XYZ((*cloud)[id])-XYZ(p)).squaredNorm()-d)<2e-6);
            }
        }
        assert(hits>0);
    }
    tree.setInputCloud(CloudPtr());
    assert(!tree.nearest(zero,1.,id,d));
}

void CheckPitch() {
    constexpr int a=4, b=124, n=130;
    std::vector<double> s(n), u(n);
    std::vector<Vec3d> path(n), rot(n,Vec3d::Zero());
    for (int i=0;i<n;++i) {
        s[i]=i;
        u[i]=std::clamp(double(i-a)/(b-a),0.,1.);
        path[i]=Vec3d(i,0.,.02*i);
    }
    for (double sign : {-1.,1.}) {
        auto p=path, angle=rot;
        Vec3d residual(.03,0.,sign*1.1);
        const Vec3d original=residual;
        assert(FitTravelPitch(a,b,s,u,p,angle,residual));
        assert(std::abs(residual.z())<.8*std::abs(original.z()));
        for (int i=0;i<n;++i) {
            const Vec3d change=p[i]-path[i]+u[i]*(residual-original);
            if (i<=a || i>=b) {
                assert(change.norm()<1e-10 && angle[i].isZero());
            }
            assert(angle[i].norm()<=.004001);
            assert(change.head<2>().norm()<=.05 && std::abs(change.z())<=.2);
            if (i>a && i<=b) assert(std::abs((p[i]-p[i-1]).norm()-(path[i]-path[i-1]).norm())<1e-10);
        }
    }
    for (Vec3d residual : {Vec3d(.3,0.,1.),Vec3d(0.,0.,.1),Vec3d(0.,0.,-2.)}) {
        auto p=path, angle=rot;
        const Vec3d original=residual;
        assert(!FitTravelPitch(a,b,s,u,p,angle,residual));
        assert(p==path && angle==rot && original==residual);
    }
    for (int i=0;i<n;++i) path[i]=Vec3d(0.,0.,i);
    Vec3d residual(0.,0.,1.);
    assert(!FitTravelPitch(a,b,s,u,path,rot,residual));
}
} // namespace lightning

int main() {
    lightning::CheckBoundedSearch();
    lightning::CheckPitch();
    return 0;
}

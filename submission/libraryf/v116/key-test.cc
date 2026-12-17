#include "common/keyframe.cc"
#include <cassert>
#include <iostream>
using namespace lightning;
int main() {
    for (size_t n : {0, 1, 55, 255, 256, 257, 4096, 15937, 32769}) {
        for (auto storage : {Keyframe::Storage::Deskewed, Keyframe::Storage::Centroid}) {
            CloudPtr c(new PointCloudType);
            c->resize(n);
            c->is_dense = false;
            c->header.frame_id = "sensor";
            c->header.stamp = 1721999023151134ULL;
            c->sensor_origin_[0] = -0.75f;
            for (size_t i = 0; i < n; ++i) {
                auto &p = c->points[i];
                p.x = -float(i)/3; p.y = 0.036f*i; p.z = i % 23;
                p.intensity = i % 225; p.timestamp = 1721999023.151134 + i*0.000001;
            }
            if (n > 17) { c->points[4].y = NAN; c->points[17].z = -0.f; }
            NavState state;
            state.timestamp_ = 1.25;
            auto k = std::make_shared<Keyframe>(8,c,state,storage,true);
            auto copy = k->ExportView(10);
            k.reset();
            auto dst = copy->GetCloud();
            assert(copy->ParallelWallsAtStart() && copy->GetID() == 10);
            assert(copy->GetState().timestamp_ == 1.25 && dst->size() == n);
            assert(dst->width == c->width && dst->height == c->height && !dst->is_dense);
            assert(dst->header.frame_id == c->header.frame_id && dst->header.stamp == c->header.stamp);
            assert(dst->sensor_origin_ == c->sensor_origin_);
            for (size_t i = 0; i < n; ++i) {
                auto &a = (*c)[i], &b = (*dst)[i];
                assert(!memcmp(&a.x, &b.x, 12) && !memcmp(&a.intensity, &b.intensity, 4));
                assert(b.data[3] == 1.f);
                if (storage == Keyframe::Storage::Deskewed)
                    assert(!memcmp(&a.timestamp, &b.timestamp, 8));
                else assert(b.timestamp == 0.);
            }
            if (n) { (*dst)[0].x=100; assert((*copy->GetCloud())[0].x != 100); }
        }
    }
    std::cout << "PASS snapshot roundtrip for both layouts, nine sizes\n";
}

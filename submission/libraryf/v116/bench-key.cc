#include "common/keyframe.cc"
#include <chrono>
#include <iostream>
#include <iomanip>
using namespace lightning;
int main(){
    NavState state;
    using clock = std::chrono::steady_clock;
    volatile float sink=0;
    for (size_t n: {2048, 12000, 26000}){
        CloudPtr c(new PointCloudType); c->resize(n);
        for (size_t i=0; i<n; i++){
            auto& p=(*c)[i]; p.x=std::sin(i*.011)*12; p.y=std::cos(i*.011)*11;
            p.z=std::sin(i*.017)*.2; p.intensity=i%151; p.timestamp=i*.00123;
        }
        for (auto storage:{Keyframe::Storage::Deskewed,Keyframe::Storage::Centroid}){
            for(int pass=0;pass<6;++pass){
                double e=0,d=0; const size_t iter=3000000/n;
                for(size_t j=0;j<iter;++j){
                    auto t0=clock::now();
                    auto k=std::make_shared<Keyframe>(8,c,state,storage,true);
                    auto t1=clock::now();
                    auto dst=k->GetCloud();
                    auto t2=clock::now();
                    sink+=(*dst)[j%n].x;
                    e+=std::chrono::duration<double,std::micro>(t1-t0).count();
                    d+=std::chrono::duration<double,std::micro>(t2-t1).count();
                }
                if(pass)std::cout<<n<<" "<<int(storage)<<" "<<pass<<" "<<e/iter<<" "<<d/iter<<std::endl;
            }
        }
    }
}

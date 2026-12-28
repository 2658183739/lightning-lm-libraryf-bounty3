// Run with c++ -std=c++17 -Isrc scripts/test_revisit_validation.cc -o /tmp/revisit-test
#include "core/loop_closing/revisit_validation.h"
#include <cassert>
#include <limits>
#include <string_view>

int main() {
    using namespace lightning::revisit;
    std::set<std::pair<int,int>> cells;
    for (int i=0; i<12; ++i) cells.emplace(i,i);
    assert(Width(cells)<1.e-6);
    for (int i=0; i<12; ++i) cells.emplace(i,-i);
    assert(Width(cells)>1.5);
    assert(!Distinct(.05,.02));
    assert(Distinct(.9,.02) && Distinct(.05,.1));
    using view=std::string_view;
    assert(Check(.5,.2,.10,.48,.40,Width(cells),.6)==nullptr);
    assert(view(Check(.5,.48,.1,.5,.5,4.,.6))=="ambiguous");
    assert(view(Check(.5,.2,.1,.50,.28,4.,.6))=="support");
    assert(view(Check(.5,.2,.1,.28,.50,4.,.6))=="support");
    assert(view(Check(.5,.2,.25,.38,.48,4.,.6))=="gain");
    assert(view(Check(.5,.2,.1,.5,.50,1.,.6))=="narrow");
    assert(view(Check(.5,.2,.1,.5,.50,4.,.37))=="diffuse");
    assert(Check(.5,.2,.1,.5,.50,4.,.38)==nullptr);
    assert(view(Check(.5,.2,.1,.5,.50,4.,.6,.05))=="biased");
    assert(Check(.5,.2,.1,.5,.50,4.,.6,.032)==nullptr);
    assert(view(Check(.5,.2,.1,.5,std::numeric_limits<double>::quiet_NaN(),4.,.6))=="invalid");
}

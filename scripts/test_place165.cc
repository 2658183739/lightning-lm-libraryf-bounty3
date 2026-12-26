// Standalone retrieval + write-quarantine checks. Compile with assertions enabled.
#include "core/lio/history162.h"
#include "core/lio/place165.h"
#include <cassert>
#include <iostream>
#include <random>
#include <limits>
using namespace lightning;
using namespace lightning::place165;

int main() {
    // A non-recent view must be retrievable without a pose prediction.
    std::mt19937 rng(27);
    auto scan = [&]() {
        std::uniform_real_distribution<float> x(-10.f, 10.f), z(-1.5f, 3.f);
        Points cloud;
        for (int i = 0; i < 640; ++i) {
            const float u = x(rng), v = x(rng);
            cloud.emplace_back(u, v, z(rng));
        }
        return cloud;
    };
    const auto query = scan(), wrong = scan();
    const R rot = Eigen::AngleAxisf(19 * bin, V::UnitZ()).toRotationMatrix();
    Points correct;
    for (const V &p : query) correct.push_back(rot * p);
    auto fetch = [&](int id, size_t, Points &out) { out = (id == 3 ? correct : wrong); };
    const auto peaks = Search(query, 22, fetch);
    assert(!peaks.empty() && peaks.front().id == 3 && peaks.front().support > .90f);
    assert((peaks.front().Rotation() - rot).norm() < 1.e-4f);
    assert(peaks.front().offset.norm() < 1.e-4f);
    assert(Search(Points(239, V::Ones()), 1, fetch).empty());
    assert(Search(Points(500, V::Ones()), 1, fetch).empty());
    assert(Search(query, 0, fetch).empty());
    int calls = 0;
    const auto none = Search(query, 100000, [&](int, size_t, Points &) { ++calls; });
    assert(none.empty() && calls <= 124);
    // At 135 stored views, the first pass visits even older indices only.
    // An incomplete view at 50 must lead back to its better neighbour.
    int coarse = 0, refined = 0;
    const auto sparse = Search(query, 135, [&](int id, size_t n, Points &out) {
        if (n == 1024) ++coarse; else ++refined;
        out = (id == 50 || id == 51) ? correct : wrong;
        if (id == 50) out.resize(420);
    });
    assert(!sparse.empty() && sparse.front().id == 51 && sparse.front().support > .90f);
    assert(coarse <= 124 && refined <= 7);
    Field sweep;
    Points translated;
    for (const auto &p : correct) translated.push_back(p+V(1.6f,-1.2f,0));
    sweep.Build(translated);
    const auto candidate=sweep.Sweep(query,5);
    assert(candidate.id==5 && (candidate.Rotation()-rot).norm()<1.e-4f);
    assert((candidate.offset-V(1.6f,-1.2f,0)).norm()<1.e-4f);
    assert(sweep.Sweep({},5).id==-1);
    // Translation and yaw are recovered jointly. Neighbours guide training
    // but cannot validate an empty or unrelated central view by themselves.
    Peak guess;
    guess.id = 2;
    guess.rank = .47f;
    guess.yaw = 19 * bin + .10f;
    auto centre = [](int i) { return V(float(i - 2), 0, 0); };
    bool unrelated = false;
    int loads = 0;
    auto neighbourhood = [&](int id, size_t limit, Points &out) {
        ++loads;
        assert(id >= 1 && id <= 3 && limit == (id == 2 ? 6144 : 4096));
        if (id == 2 && unrelated) { out.push_back(V(0, 0, -5)); return; }
        for (const auto &p : translated) out.push_back(p - centre(id));
    };
    std::vector<Peak> weak{guess};
    RefineNeighbourhood(query, 4, neighbourhood, centre, weak);
    assert(loads == 3 && weak.size() == 2 && weak[0].support > .90f);
    assert((weak[0].offset - V(1.6f, -1.2f, 0)).norm() < 1.e-4f);
    RefineNeighbourhood(query, 4, neighbourhood, centre, weak);
    assert(loads == 3);
    unrelated = true;
    weak = {guess};
    RefineNeighbourhood(query, 4, neighbourhood, centre, weak);
    assert(loads == 6 && weak.size() == 1 && weak[0].support == 0);
    RefineNeighbourhood(query, 3, neighbourhood, centre, weak);
    assert(loads == 6);
    Field bounds;
    bounds.Build({V(18.499f, 18.499f, 5.699f), V(-18.499f, -18.499f, -5.699f),
                  V(std::numeric_limits<float>::quiet_NaN(), 0, 0)});
    assert(bounds.Score({V(1,1,1)}, Peak()) == 0.f);
    // Duplicate views in distinct places are unresolved, even with perfect overlap.
    const auto twins = Search(query, 2, [&](int, size_t, Points &out) { out = correct; });
    assert(twins.size() >= 2 && twins[0].id != twins[1].id);
    // A locally plausible false lock used to release the writer after two frames.
    MapWitness lost;
    assert(lost.Begin(1., .2, .12, .95));
    for (int i=1; i<=10; ++i) assert(!lost.Ready(1.+.2*i, .9, true));
    assert(lost.Active() && lost.requires_history);
    assert(!lost.Ready(3.2, .91, true, true));
    assert(!lost.Ready(3.2, .91, true, true));
    assert(!lost.Ready(3.4, .91, true, false));
    assert(!lost.Ready(3.6, .91, true, true));
    assert(lost.Ready(3.8, .91, true, true));
    assert(!lost.Active() && !lost.requires_history);
    assert(lost.Begin(4., .2, .27, .9));
    assert(!lost.Ready(4.2, .90, true) && lost.Ready(4.4, .90, true));
    MapWitness w;
    w.since = 3.;
    for (int i=0; i<3; ++i)
        assert(!w.ConfirmView(twins[0].id, 3.+i*.2, twins[0].support, twins[1].support, .36));
    assert(w.candidate == -1 && w.Active() && !w.probation);
    assert(!w.ConfirmView(3, 4., .78, .33, .36));
    assert(!w.ConfirmView(3, 4., .78, .33, .36));
    assert(!w.ConfirmView(3, 4.5, .79, .33, .36));
    assert(w.ConfirmView(3, 4.8, .64, .35, .36));
    assert(w.Active() && w.probation && w.anchor == 3);
    assert(!w.ConfirmView(3, 4.9, .89, .2, .36));
    std::cout << "place165 retrieval, neighbouring scans, budget, ambiguity, timestamps and quarantine OK\n";
}

#include "utils/timer.h"
#include <cassert>
#include <fstream>
#include <thread>

int main(int argc, char** argv) {
    using lightning::Timer;
    assert(argc == 2);
    std::vector<std::thread> writers;
    for (int t = 0; t < 4; ++t) {
        writers.emplace_back([] {
            for (int i = 0; i < 25000; ++i) {
                Timer::Evaluate([] { Timer::Evaluate([] {}, "inner"); }, "outer");
                if (i % 1000 == 0) assert(Timer::GetMeanTime("outer") >= 0.);
            }
        });
    }
    for (int i = 0; i < 50; ++i) {
        Timer::DumpIntoFile(argv[1]);
        Timer::Clear();
    }
    for (auto& t : writers) t.join();
    Timer::Clear();
    for (int i = 0; i < 3000; ++i) Timer::Evaluate([] {}, "capped");
    Timer::DumpIntoFile(argv[1]);
    std::ifstream input(argv[1]);
    std::string line;
    int lines = 0;
    while (std::getline(input, line)) ++lines;
    assert(lines == 2001);  // header and last 2000 measurements
}

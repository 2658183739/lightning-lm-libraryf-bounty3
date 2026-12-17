"""Compile a separate lifetime-test driver using the executable's exact CMake flags."""
from pathlib import Path
import sys,subprocess,shlex
src,bld,dest=[Path(x).resolve() for x in sys.argv[1:]]
if not (bld/'src/app/CMakeFiles/run_loc_offline.dir/flags.make').is_file():
    raise SystemExit('Build the repository with CMake Unix Makefiles before starting a session test.')
app=bld/'src/app'
flags=app/'CMakeFiles/run_loc_offline.dir'
original=(src/'src/app/run_loc_offline.cc').read_text()
before,rest=original.split('lightning::YAML_IO yaml',1)
body,end=rest.split('LOG(INFO) << "done";',1)
gen='#include <malloc.h>\n#include <fstream>\n#include <unistd.h>\n'+before+r"""
        const int count = std::stoi(std::getenv("LF_REPEATS"));
        const std::string base = FLAGS_trajectory;
        std::ofstream metrics("lifetime.tsv");
        auto measure = [&](int i, const char* stage) {
            metrics << i << "\t" << stage;
            std::ifstream f("/proc/self/status");
            for (std::string line; std::getline(f, line); )
                if (!line.find("VmRSS:") || !line.find("VmHWM:") || !line.find("RssAnon:") || !line.find("Threads:"))
                    metrics << "\t" << line;
#if defined(__GLIBC__) && __GLIBC_PREREQ(2, 33)
            const auto snapshot = mallinfo2();
            metrics << "\tuordblks:\t" << snapshot.uordblks << "\tfordblks:\t" << snapshot.fordblks
                    << "\thblkhd:\t" << snapshot.hblkhd;
#endif
            metrics << std::endl;
        };
        for (int rep=1; rep<=count; ++rep) {
            FLAGS_trajectory = base+std::to_string(rep);
            measure(rep,"before");
            {
            lightning::YAML_IO yaml"""+body+r"""
            measure(rep,"finished");
            }
            measure(rep,"destroyed");
#if defined(__GLIBC__)
            // The bag, callbacks and localisation system are already destroyed.
            // Never invoke the allocator from a sensor callback.
            if (std::getenv("LF_TRIM_BETWEEN_RUNS")) {
                malloc_trim(0);
                measure(rep,"trimmed");
            }
#endif
        }
        LOG(INFO) << "done";"""+end
cc=dest/'repeat.cc'
cc.write_text(gen)
opts=[]
for line in (flags/'flags.make').read_text().splitlines():
 if line.startswith(('CXX_DEFINES =','CXX_INCLUDES =','CXX_FLAGS =')): opts+=shlex.split(line.split('=',1)[1])
link=shlex.split((flags/'link.txt').read_text())
link[link.index("-o")+1]=str(dest/'repeat')
obj=dest/'repeat.o'
idx=next(i for i,s in enumerate(link) if s.endswith('run_loc_offline.cc.o'))
link[idx]=str(obj)
subprocess.run([link[0],*opts,'-c',str(cc),'-o',str(obj)],cwd=app,check=True)
subprocess.run(link,cwd=app,check=True)

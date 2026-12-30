"""Sample a specific replay's online process via Linux procfs. No root or ROS writes."""
import argparse
import csv
import gzip
import os
import time
from pathlib import Path


def find(folder):
    prefix = os.fsencode(str(folder) + '/')
    for path in Path('/proc').glob('[0-9]*/comm'):
        try:
            if path.read_bytes().strip() != b'run_slam_online':
                continue
            if any(arg.startswith(prefix) for arg in (path.parent / 'cmdline').read_bytes().split(b'\0')):
                return path.parent
        except OSError:
            continue
    return None


def pressure(name):
    try:
        return int(Path('/proc/pressure', name).read_text().splitlines()[0].split('total=')[1])
    except (OSError, ValueError, IndexError):
        return -1


def sample(pid):
    begin = time.monotonic_ns()
    # Fields following end of comm begin at stat field 3.
    stat = (pid / 'stat').read_text().rsplit(')', 1)[1].split()
    status = dict(line.split(':', 1) for line in (pid / 'status').read_text().splitlines())
    data = dict(line.split(':', 1) for line in (pid / 'io').read_text().splitlines())
    runtime = wait = 0
    threads = 0
    for p in (pid / 'task').glob('*/schedstat'):
        try:
            exe, delay, _ = map(int, p.read_text().split())
        except (OSError, ValueError):
            continue
        runtime += exe
        wait += delay
        threads += 1
    row = [begin, stat[7], stat[9], int(stat[11]) + int(stat[12]),
           int(status['VmRSS'].split()[0]), int(status['VmHWM'].split()[0]),
           int(status['VmSwap'].split()[0]), int(data['read_bytes']), int(data['write_bytes']),
           threads, runtime, wait, pressure('cpu'), pressure('memory'), pressure('io')]
    return row + [time.monotonic_ns() - begin]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Absolute replay or suite directory containing --config')
    parser.add_argument('out', type=Path)
    parser.add_argument('--timeout', type=float, default=900, help='Maximum time waiting for process launch')
    args = parser.parse_args()
    deadline = time.monotonic() + args.timeout
    target = args.folder.resolve()
    while time.monotonic() < deadline:
        pid = find(target)
        if pid:
            break
        time.sleep(.4)
    else:
        raise SystemExit('Online process was not found')
    count = 0
    with gzip.open(args.out, 'xt', compresslevel=1) as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow('mono_ns minflt majflt cpu_ticks rss_kib peak_kib swap_kib read_bytes write_bytes threads live_run_ns live_wait_ns cpu_some_us mem_some_us io_some_us cost_ns'.split())
        while True:
            try:
                row = sample(pid)
            except (FileNotFoundError, ProcessLookupError, KeyError, IndexError):
                break
            w.writerow(row)
            count += 1
            if count % 100 == 0:
                f.flush()
            time.sleep(.05)
    print(target.name, count, 'samples', os.sysconf('SC_CLK_TCK'), 'ticks/s')
    if count == 0:
        raise SystemExit('No process data')


if __name__ == '__main__':
    main()

"""Summarize a single Gazebo run with one bt_navigator and one path_health."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import median


def summarize(path):
    with (path / 'events').open() as f:
        events = [line.split() for line in f]
    server = Counter(e[1] for e in events if e[0] == 'take').most_common(1)[0][0]
    client = Counter(e[1] for e in events if e[0] == 'send').most_common(1)[0][0]
    sends = [int(e[4]) for e in events if e[0] == 'send' and e[1] == client]
    start, end = min(sends), max(sends)
    ports = Counter()
    with (path / 'rtps').open() as f:
        for line in f:
            t, pid, direction, port, kind, *_ = line.split()
            if pid == server and direction == 'R' and kind == '22' and start <= int(t) <= end:
                ports[port] += 1
    port = ports.most_common(1)[0][0]
    drops = [0, 0]
    with (path / 'queues').open() as f:
        for line in f:
            t, dest, _, queued, lost = line.split()
            if dest == port and int(t) <= end:
                drops[int(int(t) > start)] = int(lost)
    samples, fragments, heartbeats = Counter(), Counter(), Counter()
    with (path / 'rtps').open() as f:
        for line in f:
            t, pid, direction, dest, kind, writer, seq, extra, size = line.split()
            if dest != port or not start <= int(t) <= end:
                continue
            if pid == client and direction == 'S':
                if kind == '21' and int(size) > 1024:
                    samples[writer, seq] += 1
                if kind == '7':
                    heartbeats[writer] += 1
            elif pid == server and direction == 'R' and kind == '22':
                fragments[writer, seq] += int(size)
    print(path, 'socket', port, 'drops', max(0, drops[1]-drops[0]))
    print('fragmented writer, samples, median bytes')
    for writer in sorted({key[0] for key in fragments}):
        sizes = [size for (w, seq), size in fragments.items() if writer == w]
        print(writer, len(sizes), median(sizes))
    print('large DATA writer, unique sequences, repeats, heartbeats')
    for writer in sorted({key[0] for key in samples}):
        counts = [n for (w, seq), n in samples.items() if writer == w]
        print(writer, len(counts), sum(counts)-len(counts), heartbeats[writer])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('runs', nargs='+', type=Path)
    for run in parser.parse_args().runs:
        summarize(run)

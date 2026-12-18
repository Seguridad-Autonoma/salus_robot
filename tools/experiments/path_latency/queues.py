"""Sample UDP socket memory and cumulative drops inside the isolated simulator."""
import sys
import time


def sample(stream):
    stamp = time.time_ns()
    with open('/proc/net/udp') as udp:
        next(udp)
        for line in udp:
            fields = line.split()
            queued = int(fields[4].split(':')[1], 16)
            if queued or int(fields[-1]):
                port = int(fields[1].split(':')[1], 16)
                print(stamp, port, fields[9], queued, fields[-1], file=stream)
    stream.flush()


if __name__ == '__main__':
    while True:
        sample(sys.stdout)
        time.sleep(.05)

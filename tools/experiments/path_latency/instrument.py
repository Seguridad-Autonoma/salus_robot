"""Generate a disposable path_health.py for an isolated Gazebo container."""
from argparse import ArgumentParser
from pathlib import Path

SIGNATURE = '    def _on_evaluate(self, request, response):\n'
DELAY = '''        if request.context == EvaluatePathHealth.Request.RESET:
            self._resets = getattr(self, "_resets", 0) + 1
            self._stall = self._resets == 2
        elif getattr(self, "_stall", False):
            self._stall = False
            print("TEST_DELAY", time.time_ns(), flush=True)
            time.sleep(1.78)
'''
WRAPPER = '''        start = time.time_ns()
        try:
            return self._timed_evaluate(request, response)
        finally:
            end = time.time_ns()
            stamp = request.path.header.stamp
            print("EVAL_TIMING", start, end, request.context,
                  stamp.sec * 10**9 + stamp.nanosec, len(request.path.poses),
                  response.health.reason, flush=True)

    def _timed_evaluate(self, request, response):
'''


def instrument(source, delay=False):
    if source.count(SIGNATURE) != 1 or '_timed_evaluate' in source:
        raise ValueError('expected one uninstrumented service callback')
    return source.replace(SIGNATURE, SIGNATURE + (DELAY if delay else '') + WRAPPER)


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--simulate-stall', action='store_true')
    args = parser.parse_args()
    result = instrument(args.source.read_text(), args.simulate_stall)
    compile(result, str(args.output), 'exec')
    with args.output.open('x') as target:
        target.write(result)

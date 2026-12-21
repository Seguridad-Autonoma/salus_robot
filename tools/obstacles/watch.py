import json
from pathlib import Path
import subprocess
import sys
import time

out = Path(sys.argv[1])
trial = out/'trial'
case = json.loads((out/'case.json').read_text())
quick = sys.argv[3:] in (['true'], ['queued'])
deadline = time.monotonic() + (60 if quick else 600)
pos = 0
finish = None


def wait():
    global pos, finish
    next_inspect = 0
    while (now := time.monotonic()) < deadline:
        # At 2x a one-second poll can include two seconds of post-finish
        # motion. Follow flushed events without increasing Docker traffic.
        time.sleep(.05 if quick else 1)
        if now >= next_inspect:
            next_inspect = now + 1
            if subprocess.check_output(['docker','inspect','-f','{{.State.Running}}',
                                        sys.argv[2]]).strip() != b'true':
                return 'container_exit'
            if (trial/'signals.err').exists() and 'Traceback' in (trial/'signals.err').read_text():
                return 'observer_error'
            r = ''
            if (trial/'r3.log').exists():
                r = (trial/'r3.log').read_text()
                if 'accepted=False' in r or 'Traceback' in r:
                    return 'start_error'
            if not (out/'params').exists() and 'accepted=True' in r:
                subprocess.Popen(['docker','exec',sys.argv[2],'bash','-c',
                                  'source /opt/ros/humble/setup.bash; source /trial/install/setup.bash; '
                                  'for n in route_executor planner_server controller_server path_health nav_command_server; '
                                  'do for i in 1 2 3; do data=$(timeout 6 ros2 param dump /$n); echo "$data"; [[ "$data" == *ros__parameters* ]] && break; sleep 1; done; done'],
                                 stdout=(out/'params').open('w'), stderr=subprocess.STDOUT)
        if not (trial/'signals.jsonl').exists():
            continue
        with (trial/'signals.jsonl').open() as stream:
            stream.seek(pos)
            for line in stream:
                if not line.endswith('\n'):
                    break
                pos += len(line.encode())
                t,wall,k,*v = json.loads(line)
                if k == 'event':
                    if v[0] == 'ROUTE_CHECKPOINT_REACHED' and v[1].get('input_index') == str(case['finish']):
                        return 'finish'
                    if v[0] == 'ROUTE_BLOCKED_NEEDS_OPERATOR':
                        finish = t+8
                if finish and t > finish:
                    return 'blocked'
                if t > case['limit_s']:
                    return 'ros_timeout'
    return 'quick_timeout' if quick else 'wall_timeout'


print(wait())

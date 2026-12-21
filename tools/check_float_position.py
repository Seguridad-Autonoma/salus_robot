"""Compare a strictly isolated secondary EKF with the original on identical data."""
from collections import Counter
import math
from pathlib import Path
import socket
import statistics
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import rclpy
import yaml

from check_course_recovery import exercise
from salus_localization.float_position_shadow import FloatShadow, weak_position
from salus_localization.gnss_initialization_guard import GnssInitializationGuard
from salus_localization.gnss_recapture_guard import stamp_s


class ComparisonGuard(GnssInitializationGuard):
    def __init__(self):
        super().__init__()
        self.shadow = FloatShadow()
        self.reasons = Counter()
        self.weak = self.create_publisher(Odometry, '/trial/weak_xy', 10)
        self.assisted = None
        self.create_subscription(Odometry, '/trial/assisted', self.set_assisted, 10)

    def set_assisted(self, message):
        self.assisted = message

    def on_drive(self, message):
        super().on_drive(message)
        self.shadow.drive(self, message)

    def on_local(self, message):
        super().on_local(message)
        self.shadow.local = message

    def on_position(self, message):
        accepted = self.policy.accepted_positions
        super().on_position(message)
        decision = self.shadow.evaluate(
            self, message, fixed_accepted=self.policy.accepted_positions > accepted)
        self.reasons[decision.reason] += 1
        out = weak_position(message, decision)
        if out is not None:
            assert self.rtk.fix_quality == self.rtk.RTK_FLOAT
            self.weak.publish(out)


class Trial:
    def __init__(self, scenario):
        self.scenario = scenario
        self.errors = []

    def trajectory(self, t):
        return (.92 if 6 <= t < 21 or t >= 25 else 0.,
                .92*(min(15., max(0., t-6))+max(0., t-25)))

    def drift(self, t):
        return .032 if self.scenario == 'drift' and 13 <= t < 21 else 0.

    def bias(self, t):
        if not 13 <= t < 23:
            return 0.
        if self.scenario == 'jump':
            return 1.
        if self.scenario == 'ramp':
            return .02*(t-13)
        if self.scenario == 'small':
            return .07
        if self.scenario == 'bias':
            return .18
        return .015*math.sin(4*t)

    def status(self, status, t):
        status.corrections_fresh = True
        status.correction_age_s = .2
        status.acquisition_state = status.ACQUISITION_RECEIVING
        status.delivery_state = status.DELIVERY_DELIVERING
        status.source_id = 'synthetic'
        status.received_count = 1+int(t*2)

    def record(self, guard, t, x, ready):
        if 13 <= t < 25:
            assert not ready
        if 21.5 <= t < 23:
            errors = []
            for m in (guard.estimate, guard.assisted):
                assert m is not None and 0 <= guard.now()-stamp_s(m) <= .2
                p = m.pose.pose.position
                errors.append(math.hypot(p.x-x, p.y))
            self.errors.append(errors)
        if t == 23:
            base, assisted = map(statistics.median, zip(*self.errors))
            print('RESULT', self.scenario, 'strict_m', base, 'assisted_m', assisted,
                  'decisions', guard.reasons, flush=True)
            if self.scenario == 'ramp':
                assert guard.reasons['wheel_discrepancy'] and assisted < .1
            elif self.scenario in ('jump', 'bias'):
                assert not guard.reasons['float_limited']
            else:
                assert guard.reasons['float_limited'] >= 3
            if self.scenario == 'drift':
                assert assisted < base
            assert assisted < .35


def main(scenario):
    if {n for _, n in socket.if_nameindex()} != {'lo'}:
        raise SystemExit('Requires isolated Docker --network none')
    if scenario not in ('drift', 'jump', 'bias', 'ramp', 'small'):
        raise SystemExit('Specify drift, jump, bias, ramp or small')
    rclpy.init()
    executable = get_package_prefix('robot_localization')+'/lib/robot_localization/ekf_node'
    config = Path('src/salus_localization/config/localization_global_real.yaml')
    params = yaml.safe_load(config.read_text())['salus_global_ekf']['ros__parameters']
    params.update(publish_tf=False, odom1='/localization/gnss_guarded',
                  imu1='/localization/heading_guarded')
    processes = []
    with tempfile.TemporaryDirectory() as root:
        try:
            for name, topic in [('strict', '/odometry/global'), ('assisted', '/trial/assisted')]:
                if name == 'assisted':
                    params.update(odom2='/trial/weak_xy', odom2_config=list(params['odom1_config']),
                                  odom2_relative=False, odom2_differential=False)
                path = Path(root)/f'{name}.yaml'
                path.write_text(yaml.safe_dump({name: {'ros__parameters': params}}))
                processes.append(subprocess.Popen([
                    executable, '--ros-args', '-r', f'__node:={name}', '--params-file', str(path),
                    '-r', f'odometry/filtered:={topic}']))
            exercise(guard_factory=ComparisonGuard, trial=Trial(scenario))
        finally:
            for process in processes:
                process.terminate()
                process.wait(timeout=5)
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1])

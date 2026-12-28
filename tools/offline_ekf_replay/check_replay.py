"""Synthetic checks for the isolated Humble backend. No ROS graph required."""

import os
import subprocess
import unittest

EXE = os.environ.get("EKF_REPLAY", "./replay")
ZERO = "V 0 0 0 .008 0 0 .003 0 .0003"


def replay(rows, q=".06", mode="default", prior=()):
    result = subprocess.run(
        [EXE, mode, q, *prior], input="\n".join(rows) + "\n",
        capture_output=True, text=True, check=True,
    )
    samples = [list(map(float, row.split())) for row in result.stdout.splitlines()]
    assert len(rows) == len(samples)
    return samples


def restart(seconds, speed):
    # True base moves along X. Alternate 9 mm GNSS noise on Y. G subtracts
    # the replay's rotated lever arm from the same antenna observations.
    rows = ["0 H 0 .075"]
    for i in range(1, (seconds + 3) * 20 + 1):
        stamp = i * 50_000_000
        elapsed = max(i / 20 - seconds, 0)
        velocity = speed if elapsed else 0
        rows.append(f"{stamp} V {velocity} 0 0 .008 0 0 .003 0 .0003")
        if i % 10 == 0:
            lateral = .009 * (-1) ** (i // 10)
            rows.append(
                f"{stamp} G {speed * elapsed} {lateral} .000169 0 .000169 "
                f"{stamp - 100_000_000} 0 .66 .2"
            )
    return rows


class ReplayTest(unittest.TestCase):
    def test_growth_and_restart(self):
        for seconds, speed in [(2, 1), (30, 1), (30, -1), (120, 1)]:
            with self.subTest(stopped=seconds, speed=speed):
                rows = restart(seconds, speed)
                current = replay(rows)
                trial = replay(rows, ".002")
                index = seconds * 22
                self.assertAlmostEqual(current[index][4], .075 + .06 * seconds, delta=.005)
                self.assertAlmostEqual(trial[index][4], .075 + .002 * seconds, delta=.005)
                self.assertLess(
                    max(abs(v[3]) for v in trial[index:]),
                    max(abs(v[3]) for v in current[index:]),
                )

    def test_no_motion_does_not_force_a_heading(self):
        rows = ["0 H 1.3 .05", "100000000 " + ZERO, "200000000 P 0 0 .01 0 .01"]
        for mode in ("dynamic", "default", "rest"):
            self.assertAlmostEqual(replay(rows, mode=mode)[-1][3], 1.3)

    def test_rest_experiment_expires_on_gap(self):
        rows = ["0 " + ZERO, "100000000 " + ZERO, "800000000 P 0 0 .01 0 .01"]
        before, after = replay(rows, "0", "rest")[-2:]
        self.assertGreater(after[4] - before[4], .04)

    def test_cold_start_prior(self):
        rows = ["0 " + ZERO, "100000000 H 1.5 .05"]
        self.assertLess(replay(rows, ".002")[-1][3], .1)
        self.assertGreater(replay(rows, ".002", prior=("3.29",))[-1][3], 1.4)

    def test_zero_arm_is_fixed_input(self):
        rows = restart(2, 1)
        fixed = [" ".join(row.replace(" G ", " P ").split()[:7]) if " G " in row
                 else row for row in rows]
        unlevered = [row.replace(" .66 .2", " 0 0") for row in rows]
        self.assertEqual(replay(fixed), replay(unlevered))

    def test_reject_ambiguous_inputs(self):
        for rows in (["10 " + ZERO, "5 " + ZERO], ["0 V 0"], ["0 H nan .1"],
                     ["0 H 0 .1", "1 G 0 0 .1 0 .1 1 0 .66 .2"]):
            with self.assertRaises(subprocess.CalledProcessError):
                replay(rows)


if __name__ == "__main__":
    unittest.main()

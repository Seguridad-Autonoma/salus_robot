"""Synthetic, coordinate-free checks for the offline wheel study."""
import unittest

import numpy as np

from wheel_curvature import fit, paths, speed_check, windows, yaw_rate


def circle(hz=20):
    t = np.arange(0, 6, 1/hz)
    one = np.ones_like(t)
    angle = -15 * one
    rate = .8 * np.tan(np.deg2rad(15)) / .94
    wheel = np.array([t, angle, one, one])
    command = np.array([t, one, rate*one, one, 0*one])
    imu = np.array([t, rate*one])
    return wheel, command, imu


class CurvatureTest(unittest.TestCase):

    def test_rates_and_fit(self):
        self.assertAlmostEqual(yaw_rate(-60, -1), -np.tan(np.pi/6)/.94)
        for hz, count in [(20, 13), (10, 7)]:
            w = windows(*circle(hz), count)
            self.assertEqual(w.shape, (8, 6))
            self.assertAlmostEqual(fit(w), .8)
            self.assertTrue(w[4].all())

    def test_stale_gap_brake_and_manual_excluded(self):
        wheel, cmd, imu = circle()
        wheel[3, :20] = 0
        wheel[3, 26:32] = 0
        cmd[4, 40:60] = 100
        cmd[3, 60:80] = 2
        imu[0, 80:] += 10
        with self.assertRaises(ValueError):
            fit(windows(wheel, cmd, imu, 13))

    def test_common_support_for_lag_sweep(self):
        paired = windows(*circle(), 13, shifts=(-.1, 0, .1, .2))
        self.assertGreater(paired.shape[1], 0)
        for gyro in paired[7:]:
            np.testing.assert_allclose(gyro, .8*paired[3])

    def test_antenna_arc_in_arbitrary_frame_and_bad_fix(self):
        wheel, cmd, imu = circle()
        t = np.arange(.5, 5, .5)
        rate = imu[1, 0]
        arm = .66 + .20j
        # Exact circular arc, arbitrary initial translation and orientation.
        trace = 4-3j + np.exp(.7j)*(arm-1j/rate)*(np.exp(1j*rate*t)-1)
        fix = np.array([t, trace.real, trace.imag, np.ones_like(t)])
        p = paths(wheel, cmd, fix, .8)
        self.assertEqual(p.shape, (5, 1))
        self.assertGreater(p[1, 0], .1)
        self.assertLess(p[3, 0], .001)
        self.assertLess(abs(p[4, 0]), .001)
        fix[3, 3] = 0
        self.assertEqual(paths(wheel, cmd, fix, .8).shape, (5, 0))
        fix[3, 3] = 1
        wheel[3, 40] = 0
        self.assertEqual(paths(wheel, cmd, fix, .8).shape, (5, 0))

    def test_paths_reject_brake_between_wheel_samples(self):
        wheel, cmd, _ = circle()
        t = np.arange(.5, 5, .5)
        fix = np.array([t, t, 0*t, np.ones_like(t)])
        self.assertEqual(paths(wheel, cmd, fix, .8).shape, (5, 1))
        # The two closest commands to the wheel stamps still indicate AUTO.
        brake = cmd[:, 20].copy()
        brake[0] += .025
        brake[4] = 100
        cmd = np.insert(cmd, 21, brake, axis=1)
        self.assertEqual(paths(wheel, cmd, fix, .8).shape, (5, 0))

    def test_gps_speed_uses_turn_direction_and_arm(self):
        wheel, cmd, imu = circle()
        t = np.arange(.1, 6, .5)
        rate = imu[1, 0]
        fix = np.array([t, t, t, np.ones_like(t)])
        gps = np.array([t, np.full_like(t, 1-.2*rate), np.full_like(t, .66*rate)])
        speeds = speed_check(windows(wheel, cmd, imu, 13), gps, fix)
        np.testing.assert_allclose(speeds[3], np.ones(6))
        self.assertLess(speeds[2].mean(), 1.)

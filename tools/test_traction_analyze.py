import unittest

from traction_analyze import summary


class Trial(unittest.TestCase):
    def test_stable_and_noise(self):
        data = []
        for tick in range(121):
            t = tick/20
            data.append([t, 'c', 1.2, 0, 0, 2])
            if tick % 2 == 0:
                data.append([t, 'd', 1.1 if tick else 0, 0, 0, False, False, True,
                             True, True, True, 'PI', True])
            if tick % 10 == 0:
                data.append([t, 'gps', 1.08, t-.05])
            if tick % 20 == 0:
                data.append([t, 'quality', 5])
            if tick % 3 == 0:
                data.append([t, 'trace', dict(
                    boot=3, epoch=1, ms=tick*50, seq=tick//3, missing=0, drive_age_ms=25,
                    flags=['feedback'], brake=0, steer_deg=0, duty=112, mode=0, source='pi',
                    rx_unix_s=t, filtered=1.1, ramp=1.2, target=1.2,
                    delta=dict(ok=20, zero=0, seven=0, repeat=0, jump=0))])
        run = summary(data)['runs'][0]
        self.assertEqual(run['limitations'], [])
        self.assertEqual(run['tail_signed_error_mps'], .1)
        self.assertEqual(run['tail_wheel_minus_gnss_mps'], .02)
        data[-1][2]['delta']['repeat'] = 1
        s = summary(data)
        self.assertNotIn('tail_rmse_mps', s['runs'][0])
        bucket = s['hall_patterns']['context']['forward/small_change']
        self.assertEqual(bucket['ok'], 800)
        self.assertEqual(bucket['repeat'], 1)
        self.assertAlmostEqual(bucket['rejects_per_1000'], 1.248)
        data[-1][2]['epoch'] = 2
        self.assertEqual(summary(data)['hall_patterns']['skipped'], 2)


if __name__ == '__main__':
    unittest.main()

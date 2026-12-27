"""Offline controls for the #429 recorder and incident-specific reconstruction."""
import json
from pathlib import Path
import sys
from unittest.mock import patch
import unittest

import capture


class CaptureTests(unittest.TestCase):
    def test_window_covers_only_contiguous_video(self):
        start = '2026-01-01T00:00:00+00:00'
        end = '2026-01-01T00:00:20+00:00'
        periods = [dict(start='2026-01-01T00:00:10Z', duration=10),
                   dict(start=start, duration=10)]
        self.assertTrue(capture.video_covers(periods, start, end))
        periods[1]['duration'] = 9
        self.assertFalse(capture.video_covers(periods, start, end))
        self.assertFalse(capture.video_covers(None, start, end))

    def test_invalid_duration_and_reserve_never_start_recorder(self):
        with patch('capture.subprocess.Popen') as start:
            for seconds in [0, 4, 301]:
                with self.assertRaises(ValueError):
                    capture.capture(Path.cwd(), seconds)
            with patch('capture.space_ok', return_value=False):
                with self.assertRaises(RuntimeError):
                    capture.capture(Path.cwd(), 30)
            start.assert_not_called()


def validate_replay(report):
    rows = json.loads(Path(report).read_text())
    assert [row['indices'] for row in rows] == [[229, 230, 231], [229, 230, 231], [232, 234]]
    for row in rows:
        assert row['normal_filter_keeps']
        assert row['adjacent'] == 39 and row['adjacent_min_m'] > .5
        assert row['brake_pct'] == 100 and row['brake_source'] == 3
    assert [len(row['health']) for row in rows] == [2, 4, 0]
    for row in rows[:2]:
        for msg in row['health']:
            for pose in ('last_tf', 'closest_cross_track'):
                assert msg[pose][0][:3] == msg['observed'][:3]
                assert msg[pose][1][0] == 'path_healthy'
            assert all(x[0] == 'path_healthy' for x in msg['neighbor_controls'])
    assert rows[1]['health'][0]['ms'] < rows[1]['brake_ms'] < rows[1]['health'][2]['ms']
    assert rows[2]['arc'][-1][1:] == [3, 3, 0, 0, 0, 3, 0]
    assert rows[2]['nav_events'][0][1] == 'PREDICTED_COLLISION_LATCHED'
    print('Three incidents and paired controls passed')


if __name__ == '__main__':
    if len(sys.argv) == 2:
        validate_replay(sys.argv[1])
    else:
        unittest.main()

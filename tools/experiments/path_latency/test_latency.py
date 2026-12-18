import unittest

from instrument import SIGNATURE, instrument
from report import analyze


class TestTrace(unittest.TestCase):
    def test_delayed_response_and_reused_sequence(self):
        events = [
            'send 1 a 1 10 12 0 0 0',
            'send 1 b 1 20 22 0 0 0',
            'take 2 c 1 25 26 21 21 0',
            'reply 2 c 1 35 36 0 0 0',
            'read 1 b 1 40 41 35 37 0',
            'take 2 c 1 48 49 11 11 0',
            'reply 2 c 1 60 62 0 0 0',
        ]
        log = ['EVAL_TIMING 27 33 3 0 20 ok', 'EVAL_TIMING 50 59 1 0 20 ok']
        first, second = analyze(reversed(events), log)
        self.assertEqual(first['taken'], 49)
        self.assertNotIn('read', first)
        self.assertEqual(second['context'], '3')
        self.assertEqual(second['read'], 41)

    def test_unmatched_stamp(self):
        with self.assertRaises(ValueError):
            analyze(['send 1 a 1 10 12 0 0 0', 'take 2 c 1 25 26 15 15 0'], [])

    def test_opt_in_fault(self):
        source = 'class Node:\n' + SIGNATURE + '        return response\n'
        self.assertNotIn('sleep', instrument(source))
        self.assertIn('TEST_DELAY', instrument(source, True))
        with self.assertRaises(ValueError):
            instrument(instrument(source))

    def test_only_request_heartbeat_changes(self):
        from pathlib import Path
        from xml.etree import ElementTree as ET

        from heartbeat_profile import with_heartbeat

        base = Path(__file__).resolve().parents[2] / 'polo' / 'fastdds_udp.xml'
        xml = base.read_text()
        result = with_heartbeat(xml)
        root = ET.fromstring(result)
        policy = root.find('{*}publisher')
        self.assertEqual(policy.attrib, {'profile_name': 'rq/path_health/evaluateRequest'})
        self.assertEqual(policy.findtext('.//{*}nanosec'), '100000000')
        root.remove(policy)
        expected = ET.fromstring(xml)
        ET.indent(expected)
        ET.indent(root)
        self.assertEqual(ET.tostring(root), ET.tostring(expected))
        with self.assertRaises(ValueError):
            with_heartbeat(result)

    def test_missing_receive_timestamp_preserves_round_trip(self):
        events = [
            'send 1 a 7 10 12 0 0 0', 'take 2 b 7 14 15 11 0 0',
            'reply 2 b 7 30 31 0 0 0', 'read 1 a 7 32 33 0 0 0',
        ]
        row, = analyze(events, ['EVAL_TIMING 16 28 0 0 1 ok'])
        self.assertNotIn('arrived', row)
        self.assertEqual(row['read'] - row['sent'], 23)

    def test_data_wait_and_actual_block_are_separate(self):
        from report import mission_counts

        counts = mission_counts(
            ['POLO_MOTION state=stale_odometry', 'brake_pct=100', 'brake_pct=100'],
            ['event 1 ROUTE_BLOCKED_WAITING_DATA {}', 'event 2 ROUTE_BLOCKED_WAITING {}'])
        self.assertEqual(counts['stale_odometry'], 1)
        self.assertEqual(counts['ROUTE_BLOCKED_WAITING'], 1)
        self.assertEqual(counts['ROUTE_BLOCKED_WAITING_DATA'], 1)

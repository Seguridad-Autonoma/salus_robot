import unittest

import json
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

from capture_steering_pwm import summarize, authorize, run


def trace():
    return dict(
        firmware_revision="7f0766ab",
        capture=dict(samples=128, capture="frozen", trigger_index=64, cycle=94),
        clock_anchor_request_unix_s=100, clock_anchor_reply_unix_s=100.1,
        samples=[dict(cycle=(65500+i) % 65536, pwm_percent=i-60,
                      target_sensor_deg=230, measured_sensor_deg=230,
                      flags=3, approximate_unix_s=96.15+.03*i) for i in range(128)])


class TestCapture(unittest.TestCase):
    def test_rollover_and_partial(self):
        data = trace()
        self.assertEqual(summarize(data)["count"], 128)
        data["samples"] = data["samples"][30:]
        data["capture"].update(trigger_index=34, samples=98)
        self.assertEqual(summarize(data)["count"], 98)

    def test_bad_window_never_cleared(self):
        for field, value in (("cycle", 40), ("pwm_percent", 101)):
            data = trace()
            data["samples"][10][field] = value
            with self.assertRaises(ValueError):
                summarize(data)

    def test_refuse_existing_buffer_or_other_session(self):
        for state, mode, trial in (("armed", 0, False), ("capturing", 0, False),
                                   ("frozen", 0, False), ("off", 5, False), ("off", 0, True)):
            with self.assertRaises(RuntimeError):
                authorize(dict(capture=state, temporary=trial), mode)


class Board:
    def __init__(self, fail=False):
        self.calls = []
        self.fail = fail
        self.frozen = False
        self.final = []
        self.commands = []

    def wait(self, seconds):
        pass

    def check_autonomous(self, start):
        assert start

    def request(self, op, data=b""):
        self.calls.append(op)
        if op == 11:
            return b"7f0766ab"
        if op == 5 and data == b"NV":
            return bytes(7) + b"N"
        if op == 13:
            return struct.pack("<BBBIB", 0, 0, 5, 31, 4)
        if op == 0:
            return bytes([0, 3, 128, 64, 94, 0, 0, 0]) if self.frozen else bytes(8)
        if op == 2:
            self.frozen = True
        elif op == 3:
            if self.fail and data[0] == 88:
                raise RuntimeError("download failed")
            return struct.pack("<HHHbB", (65500+data[0]) % 65536, 23000, 23100, -32, 3)
        elif op == 4:
            self.frozen = False
        elif op not in (1, 10):
            raise AssertionError(op)
        return bytes(8)


class TestSequence(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.args = SimpleNamespace(action="base", directory=Path(tmp.name),
                                    revision="7f0766ab", count=2)
        fake = patch("capture_steering_pwm.check_bag")
        fake.start()
        self.addCleanup(fake.stop)

    def test_two_complete(self):
        board = Board()
        run(board, self.args)
        self.assertEqual(board.calls.count(3), 256)
        self.assertEqual(board.calls.count(4), 1)
        self.assertTrue(board.frozen)
        paths = list(self.args.directory.glob("pwm-*.json"))
        self.assertEqual(len(paths), 2)
        for p in paths:
            self.assertEqual(summarize(json.loads(p.read_text()))["pwm_min"], -32)

    def test_transport_failure_preserves_ram(self):
        board = Board(fail=True)
        with self.assertRaisesRegex(RuntimeError, "download failed"):
            run(board, self.args)
        self.assertTrue(board.frozen)
        self.assertNotIn(4, board.calls)
        self.assertEqual(board.calls.count(1), 1)

    def test_arm_only(self):
        board = Board()
        self.args.action = "arm"
        run(board, self.args)
        self.assertEqual(board.calls, [11, 5, 0, 13, 1])

    def test_auto_accepts_compatible_revision_but_pins_for_session(self):
        self.args.revision = None
        board = Board()
        original = board.request
        revisions = iter([b"b4b86cb3", b"b4b86cb3", b"12345678"])

        def request(op, data=b""):
            return next(revisions) if op == 11 else original(op, data)

        board.request = request
        with self.assertRaisesRegex(RuntimeError, "unexpected ESP32 firmware revision"):
            run(board, self.args)
        self.assertEqual(board.calls.count(1), 1)

"""Exercise the publisher schedule without ROS traffic, wall time or a recorder."""

from unittest.mock import Mock

import pytest

from traffic import publish_events
from trial import receive_until_done


class Clock:
    def __init__(self):
        self.now = 0
        self.oversleep = 0

    def read(self):
        return self.now

    def sleep(self, seconds):
        self.now += round(seconds * 1_000_000_000) + self.oversleep
        self.oversleep = 0


@pytest.mark.parametrize("stall_ms", [0, 5, 225, 237])
def test_publish_stall_preserves_spacing_order_and_simultaneous_events(stall_ms):
    clock = Clock()
    sent = []

    def publish(topic, msg):
        sent.append((clock.now, msg))
        if msg == "blocked":
            clock.now += stall_ms * 1_000_000

    events = [(39663, "odom", "blocked"), (39664, "odom", "next"),
              (39665, "tf", "tf"), (39665, "imu", "imu"), (39685, "tf", "later")]
    stats = publish_events(events, publish, 40, clock=clock.read, sleep=clock.sleep)
    assert sent == [((ms + (stall_ms if i else 0)) * 1_000_000, msg)
                    for i, (ms, _, msg) in enumerate(events)]
    assert stats["shift_ns"] == stall_ms * 1_000_000
    assert stats["shifts"] == int(stall_ms > 0)
    if stall_ms:
        assert stats["max_lag_at_ms"] == 39663
        assert stats["max_lag_topic"] == "odom"
    assert clock.now == (40000 + stall_ms) * 1_000_000


def test_late_wakeup_and_repeated_stalls_do_not_compress_the_stream():
    clock = Clock()
    clock.oversleep = 120_000_000
    sent = []

    def publish(topic, msg):
        sent.append(clock.now)
        if msg == 1:
            clock.now += 230_000_000

    stats = publish_events([(5, "imu", 0), (10, "imu", 1), (15, "imu", 2)],
                           publish, 1, clock=clock.read, sleep=clock.sleep)
    assert sent == [125_000_000, 130_000_000, 365_000_000]
    assert stats["shift_ns"] == 350_000_000
    assert stats["shifts"] == 2


def test_small_overhead_does_not_accumulate_drift():
    clock = Clock()
    sent = []

    def publish(topic, msg):
        sent.append(clock.now)
        clock.now += 200_000

    stats = publish_events([(5, "imu", 1), (10, "imu", 2), (15, "imu", 3)],
                           publish, 1, clock=clock.read, sleep=clock.sleep)
    assert sent == [5_000_000, 10_000_000, 15_000_000]
    assert stats["shift_ns"] == 0
    assert clock.now == 1_000_000_000


@pytest.mark.parametrize("lost", [False, True])
def test_drain_follows_actual_publisher_exit(lost):
    node, executor, child = Mock(), Mock(), Mock()
    node.stopping.is_set.return_value = False
    received = []
    clock = Clock()
    # The publisher runs two seconds past its nominal end.
    child.poll.side_effect = lambda: None if clock.now < 3_000_000_000 else 0

    def spin_once(timeout_sec):
        clock.sleep(timeout_sec)
        if not lost and clock.now == 3_050_000_000:
            received.append("last")

    executor.spin_once.side_effect = spin_once
    receive_until_done(node, executor, child, received, 1, nominal_end=1,
                       clock=lambda: clock.now / 1e9)
    assert clock.now == (4_000_000_000 if lost else 3_050_000_000)
    assert received == ([] if lost else ["last"])


def test_publisher_error_is_not_treated_as_end_of_input():
    node, child = Mock(), Mock()
    node.stopping.is_set.return_value = False
    child.poll.return_value = 1
    with pytest.raises(RuntimeError, match="Publisher failed"):
        receive_until_done(node, Mock(), child, [], 1, nominal_end=1, clock=lambda: 2)

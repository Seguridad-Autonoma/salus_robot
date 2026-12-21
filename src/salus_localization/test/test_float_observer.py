import json
import random

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from salus_localization.float_observer import INPUTS, FloatObserver, Observation
from sensor_msgs.msg import Imu, NavSatFix

from salus_interfaces.msg import DriveTelemetry, GnssRtkStatus


def sample(state, i, *, fixed=False, offset=0.0, armed=True, reverse=False, stale=False):
    now = 100.0 + i * 0.5
    for j in range(9, -1, -1):
        t = now - j * 0.05
        imu = Imu()
        stamp = rclpy.time.Time(nanoseconds=round(t * 1e9)).to_msg()
        imu.header.stamp = stamp
        imu.angular_velocity.z = 0.0 if fixed else 0.001
        state.receive("imu", imu, t)
        drive = DriveTelemetry(
            stamp=stamp, fresh=True, speed_valid=True, reverse_requested=reverse, speed_mps_measured=1.6
        )
        state.receive("drive", drive, t)
    r = GnssRtkStatus(source_id="sim", received_count=i + 1, corrections_fresh=not stale)
    r.header.stamp = stamp
    r.fix_quality = r.RTK_FIXED if fixed else r.RTK_FLOAT
    r.acquisition_state = r.ACQUISITION_RECEIVING
    r.delivery_state = r.DELIVERY_DELIVERING
    state.receive("rtk", r, now)
    local = Odometry(child_frame_id="base_footprint")
    local.header.stamp = stamp
    local.header.frame_id = "odom"
    local.twist.twist.linear.x = 1.6
    state.receive("local", local, now)
    fix = NavSatFix()
    fix.header.stamp = stamp
    fix.position_covariance[0] = fix.position_covariance[4] = 0.01
    state.receive("fix", fix, now)
    flags = {
        "position_error_m": "0.01",
        "mode": "active",
        "state": "TRACKING",
        "route_ready": str(armed),
        "pause_latched": "False",
    }
    status = DiagnosticArray(
        status=[
            DiagnosticStatus(
                name="salus/gnss_guard", values=[KeyValue(key=k, value=v) for k, v in flags.items()]
            )
        ]
    )
    status.header.stamp = stamp
    state.receive("status", status, now)
    gps = Odometry()
    gps.header.stamp = stamp
    gps.header.frame_id = "map"
    gps.pose.pose.position.x = i * 0.8
    gps.pose.pose.position.y = offset
    gps.pose.covariance[0] = gps.pose.covariance[7] = 0.01
    if fixed:
        assert state.receive("gps", gps, now) is None
        return state.receive("guarded", gps, now)
    return state.receive("gps", gps, now)


def aligned():
    state = Observation()
    for i in range(10):
        result = sample(state, i, fixed=True)
    assert result.reason == "strict_fixed"
    return state


def test_long_random_float_does_not_reanchor():
    state = aligned()
    rng = random.Random(417)
    last = 0
    for i in range(10, 520):
        result = sample(state, i, offset=rng.uniform(-0.05, 0.05))
        if result.accepted:
            last = i
        if i >= 16:
            assert i - last <= 4, result
    assert state.trust.origin == 104.5
    for i in range(520, 609):
        sample(state, i, offset=rng.uniform(-0.05, 0.05))
    assert state.trust.anchor is not None
    assert sample(state, 609).reason == "trace_lost"


@pytest.mark.parametrize("slope", [0.005, 0.01, 0.03])
def test_detect_drift(slope):
    state = aligned()
    for i in range(10, 170):
        result = sample(state, i, offset=slope * max(0.0, i * 0.5 - 20))
        if result.reason == "trace_discrepancy":
            assert i > 40
            assert not sample(state, i + 1).accepted
            return
    pytest.fail("drift undetected")


@pytest.mark.parametrize("problem", ["reverse", "stale", "jump", "clock"])
def test_revoke(problem):
    state = aligned()
    for i in range(10, 15):
        result = sample(state, i)
    assert result.accepted
    if problem == "clock":
        state.receive("imu", Imu(), 1.0)
    result = sample(
        state,
        15,
        reverse=problem == "reverse",
        stale=problem == "stale",
        offset=2.391 if problem == "jump" else 0.0,
    )
    assert not result.accepted
    assert state.trust.anchor is None


def test_cannot_seed_from_raw_or_unconfirmed_fix():
    state = Observation()
    for i in range(10):
        assert not sample(state, i, fixed=True, armed=False).accepted
    assert sample(state, 10).reason == "no_fixed_reference"


def test_ros_observer_has_no_control_endpoints(capsys):
    rclpy.init()
    node = FloatObserver()
    try:
        assert {s.topic_name for s in node.subscriptions} == set(INPUTS)
        assert {p.topic_name for p in node.publishers} <= {"/parameter_events"}
        assert not list(node.clients) and not list(node.services)
        node.observe("gps", Odometry())
        event = json.loads(capsys.readouterr().out)
        assert event["reason"] == "missing_rtk" and not event["candidate"]
        node.state = aligned()
        node.tick()
        assert json.loads(capsys.readouterr().out)["would_pause"]
        assert not node.state.monitoring
        assert set(event) == {"stamp", "candidate", "reason", "would_pause", "unverified_m"}
    finally:
        node.destroy_node()
        rclpy.shutdown()

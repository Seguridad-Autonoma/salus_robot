import math

import pytest
from sensor_msgs.msg import LaserScan

from salus_web.compact_telemetry import (
    CompactTelemetryPolicy,
    normalize_telemetry_profile,
    positive_rate,
)
from salus_web.ros_gateway import quaternion_yaw_deg, scan_preview_payload
from salus_web.websocket_server import REPLACEABLE_OPS


class Clock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


def test_compact_policy_emits_first_and_transitions_but_coalesces_measurements() -> None:
    clock = Clock()
    policy = CompactTelemetryPolicy(2.0, clock)
    cache = {"goal_active": False, "robot_pose": {"lat": -31.0}}
    assert policy.observe(cache) is True
    cache["robot_pose"] = {"lat": -31.1}
    assert policy.observe(cache) is False
    assert policy.due() is False
    clock.now = 0.5
    assert policy.due() is True
    policy.mark_emitted()
    cache["goal_active"] = True
    assert policy.observe(cache) is True


@pytest.mark.parametrize("value", ["", "wifi", "debug", None])
def test_telemetry_profile_rejects_ambiguous_values(value) -> None:
    with pytest.raises(ValueError):
        normalize_telemetry_profile(value)
    assert normalize_telemetry_profile("COMPACT") == "compact"
    assert normalize_telemetry_profile("full") == "full"


@pytest.mark.parametrize("value", [0.0, -1.0, float("nan"), float("inf"), "bad"])
def test_compact_rate_rejects_invalid_values(value) -> None:
    with pytest.raises(ValueError, match="positive finite"):
        positive_rate(value, "compact_telemetry_hz")


def test_compact_policy_reduces_measurement_emissions_without_losing_transition() -> None:
    clock = Clock()
    policy = CompactTelemetryPolicy(2.0, clock)
    cache = {"goal_active": False, "robot_pose": {"lat": -31.0}}
    emissions = int(policy.observe(cache))
    for index in range(20):
        clock.now += 0.05
        cache["robot_pose"] = {"lat": -31.0 + index * 0.000001}
        policy.observe(cache)
        if policy.due():
            emissions += 1
            policy.mark_emitted()
    assert emissions < 20
    cache["goal_active"] = True
    assert policy.observe(cache) is True


def test_scan_preview_projection_is_bounded_and_leaves_nonfinite_json_safe() -> None:
    message = LaserScan()
    message.header.frame_id = "base_footprint"
    message.header.stamp.sec = 12
    message.angle_min = -1.0
    message.angle_increment = 0.1
    message.range_min = 0.4
    message.range_max = 12.0
    message.ranges = [1.0, float("inf"), math.nan, 13.0]
    payload = scan_preview_payload(message)
    assert payload is not None
    assert payload["op"] == "scan_preview"
    assert payload["stamp"] == {"sec": 12, "nanosec": 0}
    assert payload["valid_count"] == 1
    assert payload["ranges"][0] == 1.0
    assert math.isinf(payload["ranges"][1])
    assert "scan_preview" in REPLACEABLE_OPS


def test_scan_preview_projection_rejects_invalid_structural_input() -> None:
    message = LaserScan()
    message.ranges = [1.0]
    message.angle_increment = 0.1
    message.range_min = 0.4
    message.range_max = 12.0
    assert scan_preview_payload(message) is None


@pytest.mark.parametrize(
    ("yaw_deg", "expected"),
    [(0.0, 0.0), (45.0, 45.0), (135.0, 135.0), (-90.0, -90.0)],
)
def test_quaternion_yaw_projection(yaw_deg: float, expected: float) -> None:
    half_yaw = math.radians(yaw_deg) / 2.0
    assert quaternion_yaw_deg(0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)) == pytest.approx(expected)


@pytest.mark.parametrize(
    "quaternion",
    [(0.0, 0.0, 0.0, 0.0), (math.nan, 0.0, 0.0, 1.0), (0.0, 0.0, math.inf, 1.0)],
)
def test_quaternion_yaw_projection_rejects_invalid_input(quaternion: tuple[float, ...]) -> None:
    assert quaternion_yaw_deg(*quaternion) is None


def test_compact_gateway_only_copies_emissions_and_freezes_nested_state(monkeypatch):
    from threading import Lock
    from types import SimpleNamespace
    from salus_web.ros_gateway import CockpitRosGateway

    clock = Clock()
    policy = CompactTelemetryPolicy(2, clock)
    snapshots = []
    original = policy.snapshot

    def capture(cache):
        snapshots.append(clock.now)
        return original(cache)

    monkeypatch.setattr(policy, "snapshot", capture)
    messages = []
    cache = {"drive_telemetry": {"estop": False, "speed": 0}}
    gateway = SimpleNamespace(
        _telemetry_profile="compact", _lock=Lock(), _cache=cache,
        _compact_policy=policy, _emit=messages.append, _has_listeners=lambda: True,
    )
    observe = CockpitRosGateway._on_cached_telemetry_change
    observe(gateway)
    for speed in range(1, 101):
        cache["drive_telemetry"]["speed"] = speed
        observe(gateway)
    assert snapshots == [0]
    clock.now = .5
    CockpitRosGateway._on_compact_telemetry_timer(gateway)
    clock.now = .51
    cache["drive_telemetry"]["estop"] = True
    observe(gateway)
    assert snapshots == [0, .5, .51]
    assert [msg["drive_telemetry"] for msg in messages] == [
        {"estop": False, "speed": 0},
        {"estop": False, "speed": 100},
        {"estop": True, "speed": 100},
    ]


def test_scan_skips_projection_without_broadcast_listeners(monkeypatch):
    from types import SimpleNamespace
    from salus_web import ros_gateway

    calls = []
    monkeypatch.setattr(ros_gateway, "scan_preview_payload", calls.append)
    gateway = SimpleNamespace(_has_listeners=lambda: False)
    ros_gateway.CockpitRosGateway._on_scan_preview(gateway, "unused")
    assert calls == []
    gateway._has_listeners = lambda: True
    ros_gateway.CockpitRosGateway._on_scan_preview(gateway, "visible")
    assert calls == ["visible"]


def test_scan_validity_includes_both_bounds_and_excludes_nonfinite_values():
    message = LaserScan()
    message.header.frame_id = "laser"
    message.angle_increment = 0.1
    message.range_min, message.range_max = 0.5, 12.0
    message.ranges = [0.5, 12.0, 0.49, 12.1, math.inf, -math.inf, math.nan]
    assert scan_preview_payload(message)["valid_count"] == 2


@pytest.mark.parametrize("profile", ["full", "compact"])
def test_no_listeners_skip_copies_but_reconnect_sees_current_state(profile):
    from threading import Lock
    from types import SimpleNamespace
    from salus_web.ros_gateway import CockpitRosGateway

    clock = Clock()
    policy = CompactTelemetryPolicy(2, clock)
    messages = []
    cache = {"goal_active": False}
    gateway = SimpleNamespace(
        _telemetry_profile=profile, _lock=Lock(), _cache=cache,
        _compact_policy=policy, _emit=messages.append, _has_listeners=lambda: False,
    )
    gateway._cached_payload = lambda op: CockpitRosGateway._cached_payload(gateway, op)
    CockpitRosGateway._on_cached_telemetry_change(gateway)
    cache["speed"] = 1.0
    CockpitRosGateway._on_cached_telemetry_change(gateway)
    clock.now = .5
    CockpitRosGateway._on_compact_telemetry_timer(gateway)
    assert messages == []
    gateway._has_listeners = lambda: True
    assert gateway._cached_payload("state")["speed"] == 1.0
    cache["goal_active"] = True
    CockpitRosGateway._on_cached_telemetry_change(gateway)
    assert messages == [{"op": "nav_telemetry", "goal_active": True, "speed": 1.0}]

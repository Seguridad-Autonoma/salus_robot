import json
import math
import time

import pytest
import rclpy
from rclpy.parameter import Parameter
from salus_interfaces.msg import GnssRtkStatus
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from salus_localization.gps_course_heading import GpsCourseHeading


LAT = -31.4858037
LON = -64.2410570
TEST_DRIVE_TOPIC = "/test/gps_course_heading/drive"
TEST_RTK_TOPIC = "/test/gps_course_heading/rtk_status"


class CapturingPublisher:
    def __init__(self, subscription_count=1):
        self.messages = []
        self.subscription_count = subscription_count

    def publish(self, message):
        self.messages.append(message)

    def get_subscription_count(self):
        return self.subscription_count


def fix(stamp_s: int, east_m: float) -> NavSatFix:
    message = NavSatFix()
    message.header.stamp.sec = stamp_s
    message.latitude = LAT
    message.longitude = LON + east_m / (
        111_320.0 * math.cos(math.radians(LAT))
    )
    return message


def receive_fix(node, message, receive_s=None):
    stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
    node.now = lambda: stamp if receive_s is None else receive_s
    start = node.estimator.turn.last_stamp
    start = stamp-1.0 if start is None else start+0.05
    while start <= stamp+1e-8:
        node.estimator.update_motion(stamp_s=round(start, 8), now_s=round(start, 8), speed_mps=node.speed,
            steer_deg=node.steer, valid=node.steer_valid, yaw_rate_rps=node.yaw_rate)
        start += 0.05
    node.on_fix(message)


def typed_status(fix_quality: int) -> GnssRtkStatus:
    message = GnssRtkStatus()
    message.header.stamp.sec = 1
    message.fix_quality = fix_quality
    message.acquisition_state = message.ACQUISITION_RECEIVING
    message.delivery_state = message.DELIVERY_DELIVERING
    message.corrections_fresh = True
    message.received_count = 42
    return message


def prepare_for_heading(node: GpsCourseHeading) -> None:
    node.output = CapturingPublisher()
    node.debug = CapturingPublisher()
    node.speed = 1.2
    node.yaw_rate = 0.0
    node.steer = 0.0
    node.steer_valid = True


def typed_node(*, allow_float=False) -> GpsCourseHeading:
    return GpsCourseHeading(parameter_overrides=[
        Parameter("rtk_status_wire_type", value="gnss_rtk_status"),
        Parameter("allow_float_navigation", value=allow_float),
        Parameter("gps_topic", value="/test/gps_course_heading/fix"),
        Parameter("odom_topic", value="/test/gps_course_heading/odom"),
        Parameter("drive_telemetry_topic", value="/test/gps_course_heading/drive"),
        Parameter("rtk_status_topic", value=TEST_RTK_TOPIC),
        Parameter("output_topic", value="/test/gps_course_heading/output"),
        Parameter("debug_topic", value="/test/gps_course_heading/debug"),
    ])


def legacy_node() -> GpsCourseHeading:
    return GpsCourseHeading(parameter_overrides=[
        Parameter("drive_telemetry_topic", value=TEST_DRIVE_TOPIC),
        Parameter("rtk_status_topic", value=TEST_RTK_TOPIC),
    ])


def test_course_heading_evaluates_on_each_new_gps_fix() -> None:
    rclpy.init()
    node = legacy_node()
    try:
        output = CapturingPublisher()
        debug = CapturingPublisher()
        node.output = output
        node.debug = debug
        node.speed = 1.2
        node.yaw_rate = 0.0
        node.steer = 0.0
        node.steer_valid = True
        node.rtk_status = "rtk_fixed"
        node.rtk_at_monotonic = time.monotonic()

        receive_fix(node, fix(1, 0.0))
        assert debug.messages
        first = json.loads(debug.messages[-1].data)
        assert first["valid"] is False
        assert first["reason"] == "distance_below_threshold"

        receive_fix(node, fix(2, 3.0))
        second = json.loads(debug.messages[-1].data)
        assert second["valid"] is True
        assert second["reason"] == "ok"
        assert len(output.messages) == 1
        assert output.messages[0].header.stamp.sec == 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_valid_heading_waits_for_selector_discovery_without_exceeding_fix_freshness() -> None:
    rclpy.init()
    node = legacy_node()
    try:
        output = CapturingPublisher(subscription_count=0)
        debug = CapturingPublisher()
        node.output = output
        node.debug = debug
        node.speed = 1.2
        node.yaw_rate = 0.0
        node.steer = 0.0
        node.steer_valid = True
        node.rtk_status = "rtk_fixed"
        node.rtk_at_monotonic = time.monotonic()

        receive_fix(node, fix(1, 0.0))
        receive_fix(node, fix(2, 3.0))
        assert not output.messages
        assert node._pending_output is not None
        payload = json.loads(debug.messages[-1].data)
        assert payload["valid"] is True
        assert payload["pending_output"] is True
        assert payload["output_subscribers"] == 0

        output.subscription_count = 1
        node.now = lambda: 2.2
        node._flush_pending_output()
        assert len(output.messages) == 1
        assert node._pending_output is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_pending_heading_is_dropped_after_existing_fix_freshness_window() -> None:
    rclpy.init()
    node = legacy_node()
    try:
        output = CapturingPublisher(subscription_count=0)
        node.output = output
        node.debug = CapturingPublisher()
        node.speed = 1.2
        node.yaw_rate = 0.0
        node.steer = 0.0
        node.steer_valid = True
        node.rtk_status = "rtk_fixed"
        node.rtk_at_monotonic = time.monotonic()

        receive_fix(node, fix(1, 0.0))
        receive_fix(node, fix(2, 3.0))
        output.subscription_count = 1
        node.now = lambda: 3.0
        node._flush_pending_output()
        assert not output.messages
        assert node._pending_output is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def rtk_subscription_types(node: GpsCourseHeading) -> list:
    # DDS graph discovery can lag behind creation of the node's own subscriptions.
    return [sub.msg_type for sub in node.subscriptions if sub.topic_name == TEST_RTK_TOPIC]


def test_typed_wire_creates_only_the_canonical_rtk_subscription() -> None:
    rclpy.init()
    node = typed_node()
    try:
        assert rtk_subscription_types(node) == [GnssRtkStatus]
        assert node._rtk_message_type is GnssRtkStatus
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_legacy_wire_remains_the_default_and_creates_only_string_subscription() -> None:
    rclpy.init()
    node = legacy_node()
    try:
        assert rtk_subscription_types(node) == [String]
        assert node._rtk_message_type is String
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_typed_rtk_fixed_fresh_allows_course_heading() -> None:
    rclpy.init()
    node = typed_node()
    try:
        prepare_for_heading(node)
        node.on_gnss_rtk_status(typed_status(GnssRtkStatus.RTK_FIXED))
        receive_fix(node, fix(1, 0.0))
        receive_fix(node, fix(2, 3.0))
        payload = json.loads(node.debug.messages[-1].data)
        assert payload["valid"] is True
        assert payload["rtk_valid"] is True
        assert payload["reason"] == "ok"
        assert len(node.output.messages) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("fix_quality", [
    GnssRtkStatus.RTK_FLOAT,
    GnssRtkStatus.DGPS,
    GnssRtkStatus.AUTONOMOUS,
    GnssRtkStatus.NO_FIX,
    GnssRtkStatus.UNKNOWN,
])
def test_typed_non_fixed_quality_rejects_even_with_fresh_corrections(
    fix_quality: int,
) -> None:
    rclpy.init()
    node = typed_node()
    try:
        prepare_for_heading(node)
        node.on_gnss_rtk_status(typed_status(fix_quality))
        receive_fix(node, fix(1, 0.0))
        receive_fix(node, fix(2, 3.0))
        payload = json.loads(node.debug.messages[-1].data)
        assert payload["valid"] is False
        assert payload["rtk_valid"] is False
        assert payload["reason"] == "rtk_status_rejected_or_stale"
        assert not node.output.messages
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_typed_rtk_fixed_stale_rejects_course_heading() -> None:
    rclpy.init()
    node = typed_node()
    try:
        prepare_for_heading(node)
        node.on_gnss_rtk_status(typed_status(GnssRtkStatus.RTK_FIXED))
        node.rtk_at_monotonic = time.monotonic() - 3.0
        node.on_rtk(String(data="rtk_fixed"))
        receive_fix(node, fix(1, 0.0))
        receive_fix(node, fix(2, 3.0))
        payload = json.loads(node.debug.messages[-1].data)
        assert payload["valid"] is False
        assert payload["rtk_valid"] is False
        assert payload["reason"] == "rtk_status_rejected_or_stale"
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_typed_wire_does_not_fallback_to_a_later_legacy_string() -> None:
    rclpy.init()
    node = typed_node()
    try:
        prepare_for_heading(node)
        node.on_rtk(String(data="rtk_fixed"))
        receive_fix(node, fix(1, 0.0))
        receive_fix(node, fix(2, 3.0))
        payload = json.loads(node.debug.messages[-1].data)
        assert payload["valid"] is False
        assert payload["rtk_valid"] is False
        assert not node.output.messages
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_delayed_fix_is_rejected_using_reception_clock():
    rclpy.init()
    node = typed_node()
    try:
        prepare_for_heading(node)
        node.on_gnss_rtk_status(typed_status(GnssRtkStatus.RTK_FIXED))
        receive_fix(node, fix(1, 0), receive_s=2.0)
        assert json.loads(node.debug.messages[-1].data)['reason'] == 'stale_or_future_fix'
        assert not node.output.messages
        assert not node.estimator.fixes
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_fix_future_and_duplicate_stamps_never_publish():
    rclpy.init()
    node = typed_node()
    try:
        prepare_for_heading(node)
        node.on_gnss_rtk_status(typed_status(GnssRtkStatus.RTK_FIXED))
        receive_fix(node, fix(1, 0))
        receive_fix(node, fix(2, 3))
        assert len(node.output.messages) == 1
        node.on_fix(fix(2, 4))
        assert json.loads(node.debug.messages[-1].data)['reason'] == 'non_monotonic_fix'
        node.on_fix(fix(3, 5))
        assert json.loads(node.debug.messages[-1].data)['reason'] == 'stale_or_future_fix'
        assert len(node.output.messages) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_turn_motion_threshold_does_not_replace_heading_speed_threshold():
    rclpy.init()
    node = typed_node()
    try:
        assert node.estimator.min_speed_mps == 0.8
        assert node.estimator.turn.config.min_speed_mps == 0.3
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_course_preserves_body_heading_and_discards_mixed_window():
    from salus_localization.gps_course_heading import CourseHeadingEstimator

    estimator = CourseHeadingEstimator()

    def sample(t, east, speed, reverse):
        estimator.update_motion(stamp_s=t, now_s=t, speed_mps=speed, steer_deg=0.,
                                yaw_rate_rps=0., valid=True, reverse_requested=reverse)
        estimator.add_fix(0., east / 111320., t)
        return estimator.estimate(now_s=t, speed_mps=speed, steer_deg=0.,
                                  steer_valid=True, yaw_rate_rps=0.)

    for i in range(6):
        result = sample(1+i*.5, i*.5, 1., False)
    assert result.valid and result.yaw_rad == pytest.approx(0.)
    assert not sample(4., 2.5, 1., True).valid
    for i in range(6):
        result = sample(4.5+i*.5, 2.5-i*.5, -1., True)
        if i < 4:
            assert not result.valid
    assert result.valid and result.yaw_rad == pytest.approx(0.)
    assert not sample(7.5, 0., -1., False).valid
    assert not sample(8., .5, 1., False).valid


@pytest.mark.parametrize("loss", ["float", "intermittent", "timeout", "buffered"])
def test_recovery_requires_new_fixed_baseline(loss):
    rclpy.init()
    node = typed_node()
    try:
        prepare_for_heading(node)
        node.on_gnss_rtk_status(typed_status(GnssRtkStatus.RTK_FIXED))
        receive_fix(node, fix(1, 0))
        if loss == "buffered":
            node.output.subscription_count = 0
            receive_fix(node, fix(2, 3))
            assert node._pending_output is not None
        if loss == "timeout":
            node.rtk_at_monotonic -= 3
        else:
            node.on_gnss_rtk_status(typed_status(GnssRtkStatus.RTK_FLOAT))
            if loss == "float":
                receive_fix(node, fix(2, 1))
        restored = typed_status(GnssRtkStatus.RTK_FIXED)
        restored.header.stamp.sec = 3
        node.now = lambda: 3.
        node.on_gnss_rtk_status(restored)
        node.output.subscription_count = 1
        node._flush_pending_output()
        receive_fix(node, fix(3, 6))
        assert not node.output.messages
        receive_fix(node, fix(4, 7.1))
        receive_fix(node, fix(5, 8.2))
        assert len(node.output.messages) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_float_course_survives_renewal_but_not_a_stalled_counter():
    rclpy.init()
    node = typed_node(allow_float=True)
    try:
        prepare_for_heading(node)
        for t in range(1, 9):
            node.now = lambda: float(t)
            node._flush_pending_output()
            msg = typed_status(GnssRtkStatus.RTK_FLOAT)
            msg.header.stamp.sec = t
            msg.delivery_backend = msg.BACKEND_PIXHAWK_MAVROS
            msg.source_id = 'test'
            msg.correction_age_s = 1.6
            msg.received_count = min(t, 7)
            node.on_gnss_rtk_status(msg)
            node.odom_stamp_s = float(t)
            f = fix(t, t*node.speed)
            f.position_covariance[0] = f.position_covariance[4] = .01
            receive_fix(node, f)
            if t == 7:
                assert node.output.messages
                before = len(node.output.messages)
        assert not node.estimator.fixes
        assert len(node.output.messages) == before
    finally:
        node.destroy_node()
        rclpy.shutdown()

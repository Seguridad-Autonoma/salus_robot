"""Exercise the real subscription and the automatic brake boundary."""

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from salus_interfaces.msg import CmdVelFinal
from salus_navigation.nav_command_server import NavCommandServer


def test_latest_odometry_and_fail_closed(monkeypatch):
    rclpy.init(args=['--ros-args', '-p', 'experimental_collision_hold:=true',
                     '-p', 'optional_prefix_bt:=polo', '-p', 'obstacle_detection_required:=false'])
    node = NavCommandServer()
    try:
        sub = next(s for s in node._odom_receiver.subscriptions if s.topic_name == '/odometry/local')
        assert sub.qos_profile.depth == 1
        assert sub.qos_profile.reliability == ReliabilityPolicy.RELIABLE
        assert sub.callback_group is not node.default_callback_group
        commands = []
        monkeypatch.setattr(node, '_publish', commands.append)
        now = 10_000_000_000
        monkeypatch.setattr(node.get_clock(), 'now', lambda: Time(nanoseconds=now))
        request = Twist()
        request.linear.x = 1.6
        for age, speed, brake in [(None, 0., 100), (250_000_001, 1., 100),
                                  (-1, 1., 100), (0, float('nan'), 100),
                                  (250_000_000, 1., 0), (0, 1., 0)]:
            if age is not None:
                odom = Odometry()
                odom.header.stamp = Time(nanoseconds=now - age).to_msg()
                odom.twist.twist.linear.x = speed
                sub.callback(odom)
            node._on_safe(request)
            assert commands[-1].brake_pct == brake
            assert commands[-1].source == (CmdVelFinal.SOURCE_SAFETY if brake
                                           else CmdVelFinal.SOURCE_AUTO)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_odometry_refreshes_while_default_group_is_busy():
    """Hold the default group while a burst of real DDS samples arrives."""
    import time
    from rclpy.executors import SingleThreadedExecutor

    rclpy.init(args=['--ros-args', '-p', 'experimental_collision_hold:=true',
                     '-r', '/odometry/local:=/test_polo/local_odom'])
    node = NavCommandServer()
    executor = SingleThreadedExecutor()
    try:
        executor.add_node(node)
        pub = node.create_publisher(Odometry, '/test_polo/local_odom', 10)
        deadline = time.monotonic() + 3
        while not pub.get_subscription_count() and time.monotonic() < deadline:
            time.sleep(.01)
        assert pub.get_subscription_count()
        group = node.default_callback_group
        safe = next(s for s in node.subscriptions if s.topic_name == '/cmd_vel_safe')
        assert group.beginning_execution(safe)
        try:
            for seq in range(1, 9):
                msg = Odometry()
                msg.header.stamp.sec = seq
                pub.publish(msg)
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.05)
                latest = node._restart_odometry
                if latest and latest.header.stamp.sec == 8:
                    break
            assert latest and latest.header.stamp.sec == 8
        finally:
            group.ending_execution(safe)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


def test_odometry_does_not_wait_for_arbitration():
    """A busy command callback must not block the odometry handoff."""
    import threading

    rclpy.init(args=['--ros-args', '-p', 'experimental_collision_hold:=true',
                     '-p', 'optional_prefix_bt:=polo'])
    node = NavCommandServer()
    message = Odometry()
    worker = threading.Thread(target=node._on_restart_odometry, args=(message,))
    try:
        with node._lock:
            worker.start()
            worker.join(timeout=.2)
            assert not worker.is_alive()
            assert node._restart_odometry is message
    finally:
        worker.join()
        node.destroy_node()
        rclpy.shutdown()


def test_polo_receiver_under_load_and_publisher_loss(monkeypatch):
    """Use real DDS, with the navigation executor unavailable for over 250 ms."""
    import time

    topic = '/test_polo/isolated'
    rclpy.init(args=['--ros-args', '-p', 'experimental_collision_hold:=true',
                     '-p', 'optional_prefix_bt:=polo', '-p', 'obstacle_detection_required:=false',
                     '-r', '/odometry/local:=' + topic])
    node = NavCommandServer()
    commands = []
    monkeypatch.setattr(node, '_publish', commands.append)
    try:
        node.start_odometry_receiver()
        pub = node.create_publisher(Odometry, topic, 1)
        deadline = time.monotonic() + 3
        while not pub.get_subscription_count() and time.monotonic() < deadline:
            time.sleep(.01)
        assert pub.get_subscription_count() == 1
        request = Twist()
        request.linear.x = 1.6
        with node._lock:
            for _ in range(12):
                sample = Odometry()
                sample.header.stamp = node.get_clock().now().to_msg()
                sample.twist.twist.linear.x = 1.4
                pub.publish(sample)
                time.sleep(.03)
            latest = node._latest_odometry()
            assert latest is not None
            age = node._stamp_ns(sample.header.stamp) - node._stamp_ns(latest.header.stamp)
            assert 0 <= age <= 100_000_000
        node._on_safe(request)
        assert commands[-1].source == CmdVelFinal.SOURCE_AUTO
        node.destroy_publisher(pub)
        time.sleep(.27)
        node._on_safe(request)
        assert commands[-1].source == CmdVelFinal.SOURCE_SAFETY
        assert commands[-1].brake_pct == 100
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_stale_odometry_reports_callback_age_and_hold_separately(monkeypatch):
    rclpy.init(args=['--ros-args', '-p', 'experimental_collision_hold:=true',
                     '-p', 'optional_prefix_bt:=polo', '-p', 'obstacle_detection_required:=false'])
    node = NavCommandServer()
    try:
        lines = []
        now = 10_000_000_000
        monkeypatch.setattr(node.get_clock(), 'now', lambda: Time(nanoseconds=now))
        monkeypatch.setattr(node.get_logger(), 'info', lines.append)
        sample = Odometry()
        sample.header.stamp = Time(nanoseconds=now-90_000_000).to_msg()
        node._on_restart_odometry(sample)
        now += 180_000_000
        request = Twist()
        request.linear.x = 1.6
        node._on_safe(request)
        assert any("state=stale_odometry" in line and "odom_age_ns=270000000" in line
                   and "callback_age_ns=90000000 held_ns=180000000" in line for line in lines)
    finally:
        node.destroy_node()
        rclpy.shutdown()

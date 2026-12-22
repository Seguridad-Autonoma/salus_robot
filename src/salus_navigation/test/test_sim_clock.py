"""Keep simulated Nav2 timing private to the two server processes."""

from pathlib import Path
import runpy
from types import SimpleNamespace

import pytest


LAUNCH = Path(__file__).parents[1] / "launch"


def test_sim_clock_is_process_local(tmp_path):
    configure = runpy.run_path(str(LAUNCH / "navigation_core_sim.launch.py"))["_clock_environment"]
    context = SimpleNamespace(environment={"LD_LIBRARY_PATH": "/original"})
    assert configure(context, False, tmp_path) == {}
    for name in ("libnav2_costmap_2d_core.so", "libcontroller_server_core.so"):
        with pytest.raises(RuntimeError, match="Rebuild"):
            configure(context, True, tmp_path)
        (tmp_path / name).touch()
    assert configure(context, True, tmp_path) == {"LD_LIBRARY_PATH": f"{tmp_path}:/original"}
    assert context.environment == {"LD_LIBRARY_PATH": "/original"}


def test_real_launch_keeps_system_libraries():
    real = (LAUNCH / "navigation_core_real.launch.py").read_text()
    assert "nav2_sim_clock" not in real
    assert "LD_LIBRARY_PATH" not in real


def test_odom_watchdog_clock_advances_while_default_group_is_busy():
    """Reproduce 28.050 vs 28.056 s without Gazebo or any actuator."""
    import time
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from salus_navigation.nav_command_server import NavCommandServer

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'sim_motion_guard:=true',
                     '-r', '/clock:=/test_clock2x/clock'])
    node = NavCommandServer()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        pub = node.create_publisher(Clock, '/test_clock2x/clock', qos_profile_sensor_data)
        safe = next(s for s in node.subscriptions if s.topic_name == '/cmd_vel_safe')

        def tick(ns):
            msg = Clock()
            msg.clock.sec, msg.clock.nanosec = divmod(ns, 10**9)
            deadline = time.monotonic() + 1
            while node.get_clock().now().nanoseconds != ns and time.monotonic() < deadline:
                pub.publish(msg)
                executor.spin_once(timeout_sec=.01)
            assert node.get_clock().now().nanoseconds == ns

        tick(28_050_000_000)
        sample = Odometry()
        sample.header.stamp.sec = 28
        sample.header.stamp.nanosec = 56_000_000
        node._on_restart_odometry(sample)
        assert node._motion_odom_fault().endswith("age_ns=-6000000")
        assert node.default_callback_group.beginning_execution(safe)
        try:
            tick(28_056_000_000)
            assert node._motion_odom_fault() is None
            tick(28_306_000_001)
            assert node._motion_odom_fault().endswith("age_ns=250000001")
        finally:
            node.default_callback_group.ending_execution(safe)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

"""Verify arbitration with and without the optional planner on both clocks."""
import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.time import Time
from salus_interfaces.msg import CmdVelFinal, PathHealth
from salus_navigation.nav_command_server import NavCommandServer
from salus_navigation.hybrid_dispatch import HybridRealServer, HybridSimServer


@pytest.mark.parametrize("prefix,hold,rolling,profile", [
    (False, False, False, "sim"), (False, True, True, "sim"),
    (True, True, False, "sim"), (True, True, True, "sim"),
    (False, True, False, "real"), (True, True, False, "real"),
    (True, True, True, "hybrid"), (True, True, False, "hybrid_real")])
def test_independent_odometry_stop(monkeypatch, prefix, hold, rolling, profile):
    real = profile in ("real", "hybrid_real")
    args = ["--ros-args", "-p", "use_sim_time:=" + str(not real).lower(),
            "-p", "real_rolling_horizon:=true" if real else "sim_motion_guard:=true",
            "-p", "experimental_collision_hold:=" + str(hold).lower()]
    if prefix:
        args += ["-p", "optional_prefix_bt:=optional.xml"]
    if rolling:
        args += ["-p", "sim_rolling_bt:=rolling.xml"]
    rclpy.init(args=args)
    server = {"hybrid_real": HybridRealServer, "hybrid": HybridSimServer}.get(profile, NavCommandServer)
    node = server()
    try:
        assert any("sim_rolling_goal_ll" in s.srv_name for s in node.services) == rolling
        commands = []
        monkeypatch.setattr(node._final_pub, "publish", commands.append)
        now = 10000000000
        monkeypatch.setattr(node.get_clock(), "now", lambda: Time(nanoseconds=now))
        node._arbiter.set_scan_received(node._now_s(), source_age_s=0.)
        node._arbiter.set_path_health(PathHealth(state=0, reason="path_healthy"))
        cmd = Twist()
        cmd.linear.x = 1.6
        node._on_safe(cmd)
        assert commands[-1].brake_pct == 100
        sample = Odometry()
        sample.header.stamp = Time(nanoseconds=now).to_msg()
        sample.twist.twist.linear.x = 1.6
        node._on_restart_odometry(sample)
        now -= 3000000
        assert node._motion_odom_fault().endswith("age_ns=-3000000")
        node._on_safe(cmd)
        assert commands[-1].brake_pct == 100
        now += 3000000
        now += 250000000
        node._on_safe(cmd)
        assert commands[-1].twist.linear.x == 1.6
        now += 1
        node._watch_motion()
        assert commands[-1].source == CmdVelFinal.SOURCE_SAFETY
        assert commands[-1].brake_pct == 100
        node._on_safe(cmd)
        assert commands[-1].brake_pct == 100
        node._on_safe(Twist())
        assert commands[-1].brake_pct == 100
        sample.header.stamp = Time(nanoseconds=now).to_msg()
        node._on_restart_odometry(sample)
        node._watch_motion()
        assert commands[-1].twist.linear.x == 0
        node._on_safe(cmd)
        assert commands[-1].twist.linear.x == 1.6
        for reason in ("clearance_degraded", "path_collision"):
            node._on_path_health(PathHealth(state=PathHealth.REPLAN, reason=reason))
            assert commands[-1].brake_pct == 100
            node._on_safe(cmd)
            assert commands[-1].brake_pct == 100
            node._on_path_health(PathHealth(state=PathHealth.REPLAN, reason="far_obstacle_observed"))
            node._on_safe(cmd)
            assert commands[-1].brake_pct == 100
            node._on_path_health(PathHealth(state=PathHealth.KEEP_PATH, reason="path_healthy"))
            node._on_safe(cmd)
            assert commands[-1].twist.linear.x == 1.6
        node._arbiter.set_manual_mode(True)
        now += 300000000
        before = len(commands)
        node._watch_motion()
        assert len(commands) == before
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("server", [NavCommandServer, HybridRealServer])
def test_only_clearance_may_request_the_experimental_path_brake(monkeypatch, server):
    rclpy.init(args=["--ros-args", "-p", "real_rolling_horizon:=true",
                    "-p", "experimental_collision_hold:=true",
                    "-p", "experimental_path_brake:=true"])
    node = server()
    try:
        sent = []
        monkeypatch.setattr(node._final_pub, "publish", sent.append)
        now = 10_000_000_000
        monkeypatch.setattr(node.get_clock(), "now", lambda: Time(nanoseconds=now))
        node._goal_pending = True
        node._arbiter.set_scan_received(node._now_s(), source_age_s=0.)
        sample = Odometry()
        sample.header.stamp = Time(nanoseconds=now).to_msg()
        sample.twist.twist.linear.x = 1.5
        node._on_restart_odometry(sample)
        twist = Twist()
        twist.linear.x = 1.6
        good = PathHealth(state=PathHealth.KEEP_PATH, reason="path_healthy")
        clearance = PathHealth(state=PathHealth.REPLAN, reason="clearance_degraded")
        node._on_path_health(good)
        node._on_safe(twist)
        assert sent[-1].twist.linear.x == 1.6
        node._on_path_health(clearance)
        node._on_safe(twist)
        for cmd in sent[-2:]:
            assert cmd.source == CmdVelFinal.SOURCE_PATH_BRAKE
            assert cmd.brake_pct == 100 and cmd.twist == Twist()
        node._on_path_health(good)
        assert sent[-1].brake_pct == 100
        node._on_safe(twist)
        assert sent[-1].twist.linear.x == 1.6
        node._on_path_health(PathHealth(state=PathHealth.REPLAN, reason="path_collision"))
        assert sent[-1].source == CmdVelFinal.SOURCE_SAFETY
        node._goal_cancel_requested = True
        node._on_path_health(clearance)
        assert sent[-1].source == CmdVelFinal.SOURCE_SAFETY
        node._goal_cancel_requested = False
        node._arbiter.set_scan_received(node._now_s(), source_age_s=10.)
        node._on_path_health(clearance)
        assert sent[-1].source == CmdVelFinal.SOURCE_SAFETY
        node._arbiter.set_scan_received(node._now_s(), source_age_s=0.)
        node._arbiter.predicted_collision_latched = True
        node._on_path_health(clearance)
        assert sent[-1].source == CmdVelFinal.SOURCE_SAFETY
        node._arbiter.predicted_collision_latched = False
        node._on_path_health(clearance)
        node._publish(node._arbiter.stop(CmdVelFinal.SOURCE_SAFETY, 100))
        assert sent[-1].source == CmdVelFinal.SOURCE_SAFETY
        now += 250_000_001
        node._watch_motion()
        assert sent[-1].source == CmdVelFinal.SOURCE_SAFETY
        assert sent[-1].brake_pct == 100
        node._on_path_health(clearance)
        assert sent[-1].source == CmdVelFinal.SOURCE_SAFETY
    finally:
        node.destroy_node()
        rclpy.shutdown()

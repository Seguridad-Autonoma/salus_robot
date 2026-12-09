"""Gazebo-only experiment for replacing FollowPath without a terminal stop."""

import argparse
import json
import math
import statistics
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point32, PoseStamped
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from salus_interfaces.msg import PathHealth, ProjectedKeepoutPolygon, ProjectedKeepoutState
from salus_interfaces.srv import EvaluatePathHealth


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("sequential", "ahead", "blocked"))
    parser.add_argument("--sequential-wait", type=float, default=0.45,
                        help="Simulated seconds of costmap confirmation delay in the baseline")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("simulation_straight_handoff")
    planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    controller = ActionClient(node, FollowPath, "/follow_path")
    health = node.create_client(EvaluatePathHealth, "/path_health/evaluate")
    reference = node.create_publisher(Path, "/route_executor/preference_path", 1)
    keepouts = node.create_publisher(
        ProjectedKeepoutState, "/handoff_experiment/keepout",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    samples = []
    plan_calls = 0

    def observe(msg):
        p = msg.pose.pose.position
        stamp = msg.header.stamp
        samples.append((stamp.sec + stamp.nanosec / 1e9, p.x, p.y,
                        msg.twist.twist.linear.x, msg.twist.twist.angular.z))

    def pose(x):
        result = PoseStamped()
        result.header.frame_id = "map"
        result.pose.position.x = float(x)
        result.pose.orientation.w = 1.0
        return result

    def publish_reference():
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = node.get_clock().now().to_msg()
        path.poses = [pose(x) for x in (0, 15, 34)]
        reference.publish(path)

    def until(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError("timed out waiting for simulation")
            rclpy.spin_once(node, timeout_sec=0.05)

    def result(future, timeout=12):
        until(future.done, timeout)
        return future.result()

    def plan(x):
        nonlocal plan_calls
        plan_calls += 1
        goal = ComputePathToPose.Goal(goal=pose(x), planner_id="GridBased")
        handle = result(planner.send_goal_async(goal))
        if not handle.accepted:
            return None
        response = result(handle.get_result_async())
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            return None
        path = response.result.path
        if len(path.poses) < 2:
            return None
        end = path.poses[-1].pose.position
        if math.hypot(end.x - x, end.y) > 0.75:
            return None
        request = EvaluatePathHealth.Request(
            path=path, context=EvaluatePathHealth.Request.CANDIDATE, goals=[goal.goal])
        if result(health.call_async(request)).health.state != PathHealth.KEEP_PATH:
            return None
        return path

    def follow(path):
        handle = result(controller.send_goal_async(
            FollowPath.Goal(path=path, controller_id="FollowPath")))
        if not handle.accepted:
            raise RuntimeError("FollowPath rejected the path")
        return handle.get_result_async()

    try:
        # This tool requires independent Gazebo pose and simulation time.
        node.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        subscription = node.create_subscription(Odometry, "/simulation/ground_truth", observe, 10)
        assert planner.wait_for_server(45) and controller.wait_for_server(15)
        assert health.wait_for_service(10)
        timer = node.create_timer(0.25, publish_reference)
        until(lambda: samples and node.get_clock().now().nanoseconds > 0, 15)
        if args.mode == "blocked":
            until(lambda: keepouts.get_subscription_count() > 0, 5)
            mask = ProjectedKeepoutState(revision=1)
            mask.header.frame_id = "map"
            polygon = ProjectedKeepoutPolygon(zone_id="experiment_blocked_goal")
            polygon.outer.points = [
                Point32(x=float(x), y=float(y))
                for x, y in [(24, -6), (38, -6), (38, 6), (24, 6)]
            ]
            mask.polygons = [polygon]
            keepouts.publish(mask)
        start_wall = time.monotonic()
        until(lambda: time.monotonic() - start_wall >= 5, 7)
        initial = plan(15)
        if initial is None:
            raise RuntimeError("first segment was not admissible")
        current = follow(initial)
        if args.mode == "sequential":
            assert result(current, 40).status == GoalStatus.STATUS_SUCCEEDED
            completed_at = samples[-1][0]
            until(lambda: samples[-1][0] >= completed_at + args.sequential_wait, 8)
        else:
            until(lambda: samples[-1][1] >= 8.0 or current.done(), 30)
        t0 = samples[-1][0]
        upcoming = plan(34)
        if upcoming is None:
            assert args.mode == "blocked"
            assert result(current, 40).status == GoalStatus.STATUS_SUCCEEDED
            until(lambda: abs(samples[-1][3]) < 0.05, 8)
            assert samples[-1][1] < 17
            print(json.dumps({"mode": args.mode, "calls": plan_calls, "stopped_x": samples[-1][1]}))
            return
        assert args.mode != "blocked", "blocked goal unexpectedly admitted"
        if args.mode == "ahead":
            assert not current.done(), "handoff missed the active goal"
            until(lambda: samples[-1][1] >= 11.0 or current.done(), 8)
            assert not current.done(), "handoff missed the active goal"
        boundary = samples[-1][0]
        second = follow(upcoming)
        assert result(second, 50).status == GoalStatus.STATUS_SUCCEEDED
        window = [s for s in samples if boundary-0.6 <= s[0] <= boundary+1.0]
        print(json.dumps({
            "mode": args.mode, "calls": plan_calls, "plan_and_wait_sim_s": boundary-t0,
            "min_speed_mps": min(s[3] for s in window),
            "max_abs_y_m": max(abs(s[2]) for s in samples),
            "max_abs_yaw_rate_rad_s": max(abs(s[4]) for s in window),
            "median_speed_mps": statistics.median(s[3] for s in window),
        }))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

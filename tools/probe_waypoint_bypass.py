"""Exercise a blocked checkpoint in a loop managed by the route executor."""

import json
import math
import os
import subprocess
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose
from tf2_msgs.msg import TFMessage
from salus_interfaces.msg import WaypointBypassPermit

from probe_truck_sim import spawn_truck, trailer_metrics
from salus_navigation.path_health import costmap_view_from_message
from salus_navigation.restart_clearance import footprint_cells
from smoke_route_executor_sim import LAT, LON, Smoke, call, request_from_pose, route_event
from smoke_runtime import SmokeRuntime


def main():
    rclpy.init()
    node = Smoke()
    poses = []
    permits = []
    node.create_subscription(
        WaypointBypassPermit, "/route_executor/bypass_permit", permits.append, 10)

    def on_world_pose(message):
        for item in message.transforms:
            if item.child_frame_id == "salus_ackermann":
                value = item.transform
                pose = Pose()
                pose.position.x = value.translation.x
                pose.position.y = value.translation.y
                pose.orientation = value.rotation
                poses.append(pose)
                return
    node.create_subscription(TFMessage, "/truck/world_poses", on_world_pose, 10)
    output = Path(os.environ["SMOKE_ARTIFACT_DIR"]) / "waypoint_bypass.json"
    node.runtime = SmokeRuntime(node, "waypoint-bypass", output.with_suffix(".runtime.json"), global_timeout_s=260.)
    second_lap = os.environ.get("TRUCK_VERIFY_NEXT_LAP") == "true"
    first_lap_metrics = None
    try:
        node.runtime.wait("route ready", node.startup_ready, 45, stimulate=node.poll_bt_state)
        node.runtime.wait("global pose", lambda: bool(node.odom), 5)
        request = request_from_pose(node.odom[-1].pose.pose, loop=True)
        blocked_successor = os.environ.get("TRUCK_BLOCK_SUCCESSOR") == "true"
        # Keep the second obstacle within LiDAR range and beside, rather than
        # occluded behind, the first truck for the occupied-successor case.
        successor = (14., 3.) if blocked_successor else (30., 0.)
        points = [(-6., 0.), (8.8, -.85), successor, (36., 14.), (0., 16.)]
        if second_lap:
            # Rounded return legs avoid asking a stopped Ackermann rover to
            # change direction by 90 degrees at a single checkpoint.
            points = [
                (-3., 0.), (8.8, -.85), successor,
                (39., 4.), (43., 12.), (39., 20.), (30., 24.), (0., 24.),
                (-9., 20.), (-13., 12.), (-9., 4.),
            ]
        request.lats = [LAT + y / 111_320. for x, y in points]
        request.lons = [LON + x / (111_320. * math.cos(math.radians(LAT))) for x, y in points]
        request.yaws_deg = [math.nan] * len(points)
        request.leg_spacing_m = 0.
        request.waypoint_action_jsons = [""] * len(points)
        node.runtime.wait("Gazebo world pose", lambda: bool(poses), 10)
        spawn_truck(14.5, -.85, 12.)
        if blocked_successor:
            spawn_truck(successor[0] + 2., successor[1], 4., name="truck_successor")
        initial_maps = len(node.global_costmaps)
        node.runtime.wait("costmap sees parked truck",
                          lambda: len(node.global_costmaps) >= initial_maps + 3, 12)
        assert call(node, node.set, request).ok
        enabled = os.environ.get("EXPERIMENTAL_COLLISION_HOLD") == "true"
        try:
            if not enabled:
                node.runtime.wait("blocked goal aborts",
                                  lambda: route_event(node, "GOAL_RESULT_ABORTED"), 55)
                assert not route_event(node, "ROUTE_CHECKPOINT_REACHED", 2)
                return
            if blocked_successor:
                node.runtime.wait("successor requires intervention",
                                  lambda: route_event(node, "ROUTE_BLOCKED_NEEDS_OPERATOR"), 70)
                assert not route_event(node, "ROUTE_CHECKPOINT_SKIPPED", 1)
                assert not route_event(node, "ROUTE_CHECKPOINT_REACHED", 2)
                assert not route_event(node, "COLLISION_HOLD_RELEASED")
                return
            node.runtime.wait("next checkpoint reached",
                              lambda: route_event(node, "ROUTE_CHECKPOINT_REACHED", 2), 90)
            first_lap_metrics = trailer_metrics(poses, 14.5, -.85, 12.)
            if second_lap:
                skipped = route_event(node, "ROUTE_CHECKPOINT_SKIPPED", 1)
                assert skipped is not None
                assert not route_event(node, "ROUTE_CHECKPOINT_REACHED", 1)
                first = {item.key: item.value for item in skipped.details}
                result = subprocess.run(
                    ["ign", "service", "-s", "/world/salus_empty/remove", "--reqtype",
                     "ignition.msgs.Entity", "--reptype", "ignition.msgs.Boolean",
                     "--timeout", "5000", "--req", 'name: "truck_proxy", type: MODEL'],
                    capture_output=True, text=True, timeout=8, check=True,
                )
                if "data: true" not in result.stdout:
                    raise RuntimeError(f"Gazebo refused truck removal: {result.stdout} {result.stderr}")
                node.runtime.wait("previously omitted checkpoint reached next lap",
                                  lambda: route_event(node, "ROUTE_CHECKPOINT_REACHED", 1), 140)
                reached = route_event(node, "ROUTE_CHECKPOINT_REACHED", 1)
                second = {item.key: item.value for item in reached.details}
                assert second["mission_id"] == first["mission_id"]
                assert int(second["loop_iteration"]) == int(first["loop_iteration"]) + 1
                assert sum(event.code == "ROUTE_CHECKPOINT_SKIPPED"
                           for event in node.events) == 1
        finally:
            print("goal footprint cost counts:", [
                {cost: cells.count(cost) for cost in (253, 254, 255)}
                if (cells := footprint_cells(costmap_view_from_message(message), 8.81, -.85, 0., .35))
                else None for message in node.global_costmaps[-20:]
            ], flush=True)
            output.write_text(json.dumps([
                (e.code, {v.key: v.value for v in e.details}) for e in node.events
                if e.code.startswith(("ROUTE_", "COLLISION_HOLD"))
            ], indent=2) + "\n")
        release = route_event(node, "COLLISION_HOLD_RELEASED")
        hold_id = next(item.value for item in release.details if item.key == "waypoint_hold_id")
        if hold_id.startswith("early-"):
            # Guarded holds have opaque IDs. Check the first restart against
            # the permit stream for this hold, in the same ROS time domain.
            matching = [permit for permit in permits if permit.hold_id == hold_id]
            assert matching, "no permit observed for the released hold"
            hold_ns = matching[0].stamp.sec * 10**9 + matching[0].stamp.nanosec
            assert any(not permit.reason and permit.valid_until != permit.stamp
                       for permit in matching)
        else:
            hold_ns = int(hold_id)
        first_positive = next(command for stamp, command in node.final_stamped
                              if stamp >= hold_ns and command.twist.linear.x > 0)
        assert first_positive.twist.linear.x == 1.2
        assert route_event(node, "ROUTE_CHECKPOINT_SKIPPED", 1)
        if not second_lap:
            assert not route_event(node, "ROUTE_CHECKPOINT_REACHED", 1)
        metrics = first_lap_metrics
        output.with_suffix(".metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
        assert metrics["entire_footprint_passed_trailer"]
        assert metrics["minimum_footprint_gap_lower_bound_m"] >= .35
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

"""Real and simulated recovery with no mission or actuator transport."""
from pathlib import Path
import runpy

import pytest
import rclpy
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription

from salus_navigation.route_executor_node import RouteExecutorNode


@pytest.mark.parametrize("simulated", [True, False])
@pytest.mark.parametrize("enabled", [True, False])
def test_recovery_switch_is_independent_of_clock(simulated, enabled):
    args = ["--ros-args"]
    for key, value in dict(
        use_sim_time=simulated, early_occupied_bypass=True,
        experimental_waypoint_occupancy_evidence=True, require_route_preference_ack=True,
        require_gnss_route_ready=not simulated, experimental_successor_probe=enabled,
        experimental_adopt_successor=enabled, experimental_keep_validated_successor=enabled,
        short_clearance_retry=enabled,
    ).items():
        args.extend(["-p", f"{key}:={str(value).lower()}"])
    rclpy.init(args=args)
    try:
        node = RouteExecutorNode()
        try:
            assert (node._successor_probe is not None) == enabled
            assert node._adopt_successor == enabled
            assert node._recovery.short_clearance_retry == enabled
            topics = {s.topic_name for s in node.subscriptions}
            assert ("/path_health/terminal_waypoint" in topics) == enabled
            assert (node._route_start_guard is not None) == (not simulated)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("missing", [
    "", "gnss_guard_mode", "route_preference", "experimental_collision_hold",
    "experimental_collision_restart", "experimental_waypoint_occupancy_evidence",
    "early_occupied_bypass", "direct_path_probe", "patrol_recovery",
])
def test_real_composition_requires_all_guards(missing):
    path = Path(__file__).parents[1] / "launch" / "navigation_real.launch.py"
    desc = runpy.run_path(str(path))["generate_launch_description"]()
    ctx = LaunchContext()
    for entity in desc.entities:
        if entity.__class__.__name__ == "DeclareLaunchArgument":
            entity.execute(ctx)
    ctx.launch_configurations.update(
        gnss_guard_mode="active", early_occupied_bypass="true", patrol_recovery="true",
        experimental_collision_restart="true", experimental_collision_hold="true",
        route_preference="true", direct_path_probe="true",
        experimental_waypoint_occupancy_evidence="true")
    if missing:
        ctx.launch_configurations[missing] = "off" if missing == "gnss_guard_mode" else "false"
    profiles = [dict(a.launch_arguments)["patrol_recovery"].perform(ctx).lower()
                for a in desc.entities if isinstance(a, IncludeLaunchDescription)
                and "patrol_recovery" in dict(a.launch_arguments)]
    assert profiles == ["false" if missing else "true"] * 2

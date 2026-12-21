"""Exercise wall-clock rolling dispatch without a vehicle or a running Nav2 stack."""
from pathlib import Path
from unittest.mock import Mock

import pytest
import rclpy
from salus_navigation.nav_command_server import NavCommandServer
from salus_navigation.route_executor_node import RouteExecutorNode


@pytest.mark.parametrize("sim,real,simulation,expected", [
    (False, False, False, None), (False, False, True, None),
    (True, True, False, None), (True, False, True, "sim_rolling_goal_ll"),
    (False, True, False, "rolling_goal_ll"),
])
def test_clock_specific_service(sim, real, simulation, expected):
    args = ["--ros-args"]
    for k, v in dict(use_sim_time=sim, real_rolling_horizon=real,
                     sim_rolling_horizon=simulation, experimental_collision_hold=True,
                     require_fresh_route_start_pose=True).items():
        args.extend(["-p", f"{k}:={str(v).lower()}"])
    if simulation:
        args.extend(["-p", "sim_rolling_bt:=simulation.xml"])
    rclpy.init(args=args)
    try:
        server = NavCommandServer()
        executor = RouteExecutorNode()
        try:
            names = [s.srv_name for s in server.services if s.srv_name.endswith("rolling_goal_ll")]
            assert names == (["/nav_command_server/" + expected] if expected else [])
            assert executor._rolling == bool(expected)
            if expected:
                assert executor._rolling_client.srv_name == names[0]
                assert server._motion_guard
            if expected == "rolling_goal_ll":
                from salus_interfaces.srv import SetNavGoalLL
                service = next(s for s in server.services if s.srv_name == names[0])
                server._request_map_goals = Mock(return_value="")
                req = SetNavGoalLL.Request()
                req.lats = [0., 0., 0.]
                req.lons = [0., 0., 0.]
                req.yaws_deg = [0., 0., 0.]
                req.map_xs = [34., 99., 152.]
                req.map_ys = [0., 0., 0.]
                result = service.callback(req, SetNavGoalLL.Response())
                assert result.ok
                path = Path(server._request_map_goals.call_args.kwargs["rolling_bt"])
                assert path.is_file() and path.name == "navigation_rolling.xml"
                server._arbiter.set_manual_mode(True)
                assert not service.callback(req, SetNavGoalLL.Response()).ok
                server._request_map_goals.assert_called_once()
        finally:
            executor.destroy_node()
            server.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("node,missing", [
    (NavCommandServer, "experimental_collision_hold"),
    (NavCommandServer, "obstacle_detection_required"),
    (RouteExecutorNode, "require_fresh_route_start_pose"),
])
def test_real_requires_guards(node, missing):
    args = ["--ros-args", "-p", "real_rolling_horizon:=true"]
    for guard in ("experimental_collision_hold", "obstacle_detection_required",
                  "require_fresh_route_start_pose"):
        args.extend(["-p", f"{guard}:={str(guard != missing).lower()}"])
    rclpy.init(args=args)
    try:
        with pytest.raises(ValueError, match="real rolling horizon requires"):
            node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("filename", ["navigation_real", "route_executor_real"])
@pytest.mark.parametrize("enabled", [False, True])
def test_real_launch_propagates_switch_without_starting_nodes(filename, enabled):
    import runpy
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters

    path = Path(__file__).parents[1] / "launch" / (filename + ".launch.py")
    desc = runpy.run_path(str(path))["generate_launch_description"]()
    ctx = LaunchContext()
    for action in desc.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    key = "real_rolling_horizon"
    assert ctx.launch_configurations[key] == "true"
    node = next(a for a in desc.entities if isinstance(a, Node))
    if not enabled:
        ctx.launch_configurations[key] = "false"
    settings = evaluate_parameters(ctx, node._Node__parameters)[0]
    assert settings[key] is enabled
    if filename == "navigation_real":
        forwarded = [dict(a.launch_arguments)[key].perform(ctx) for a in desc.entities
                     if isinstance(a, IncludeLaunchDescription)
                     and key in dict(a.launch_arguments)]
        assert forwarded == [str(enabled).lower()]

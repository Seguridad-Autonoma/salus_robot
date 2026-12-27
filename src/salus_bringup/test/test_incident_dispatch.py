"""Evaluate recorder parameters without executing launch processes."""

from pathlib import Path
import runpy

import pytest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


@pytest.mark.parametrize("profile", ["real_mvp", "integration_sim", "sim_operational"])
@pytest.mark.parametrize("override", [None, "true", "false"])
def test_recorder_defaults_to_hybrid_independently_of_recording(profile, override):
    path = Path(__file__).parents[1] / "launch" / f"{profile}.launch.py"
    actions = runpy.run_path(str(path))["generate_launch_description"]().entities
    ctx = LaunchContext()
    key = "incident_hybrid_dispatch"
    enabled = override != "false"
    if override is not None:
        ctx.launch_configurations[key] = override
    for arg in actions:
        if isinstance(arg, DeclareLaunchArgument) and (
            arg.name.startswith("incident_") or arg.name == "use_sim_time"
        ):
            arg.execute(ctx)
    assert ctx.launch_configurations[key] == str(enabled).lower()
    assert ctx.launch_configurations["incident_recording"] == "false"
    if profile == "sim_operational":
        forwarded = [dict(a.launch_arguments)[key] for a in actions
                     if isinstance(a, IncludeLaunchDescription)
                     and key in dict(a.launch_arguments)]
        assert [v.perform(ctx) for v in forwarded] == [str(enabled).lower()]
        return
    recorder, = [a for a in actions if isinstance(a, Node)
                 and a.node_executable == "incident_recorder"]
    assert not recorder.condition.evaluate(ctx)
    ctx.launch_configurations["incident_recording"] = "true"
    assert recorder.condition.evaluate(ctx)
    parameters, = evaluate_parameters(ctx, recorder._Node__parameters)
    assert parameters["hybrid_dispatch"] is enabled
    assert parameters["active_queries"] is False

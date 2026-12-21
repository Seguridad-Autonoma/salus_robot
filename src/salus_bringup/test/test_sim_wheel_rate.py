"""Gazebo wheel sampling must switch both ends of the legacy pipeline."""
from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import pytest


@pytest.mark.parametrize("rate,profile,fast", [
    ("10", "legacy", False), ("20", "legacy", True), ("20", "canonical", False),
])
def test_sim_wheel_rate(rate, profile, fast):
    path = Path(__file__).parents[1] / "launch/integration_sim.launch.py"
    actions = runpy.run_path(str(path))["generate_launch_description"]().entities
    context = LaunchContext()
    context.launch_configurations.update(sim_wheel_hz=rate, vehicle_io_profile=profile)
    values = {}
    for action in actions:
        if isinstance(action, DeclareLaunchArgument) and action.name == "sim_wheel_hz":
            assert perform_substitutions(context, action.default_value) == "10"
        if isinstance(action, IncludeLaunchDescription):
            for key, value in action.launch_arguments:
                if key in ("enable_wheel_samples", "wheel_input_topic"):
                    assert key not in values
                    values[key] = perform_substitutions(
                        context, normalize_to_list_of_substitutions(value))
    assert values == {
        "enable_wheel_samples": str(fast).lower(),
        "wheel_input_topic": ("/controller/wheel_samples" if fast
                              else "/controller/drive_telemetry"),
    }

from pathlib import Path
import runpy

import pytest
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription


@pytest.mark.parametrize("profile,headless,expected", [
    ("nvidia", "true", "-r -s --headless-rendering"),
    ("nvidia", "false", "-r"),
    ("cpu", "true", "-r -s"),
    ("", "true", "-r -s"),
])
def test_gazebo_rendering(monkeypatch, profile, headless, expected):
    monkeypatch.setenv("SALUS_POLO_RENDERER", profile)
    path = Path(__file__).parents[1] / "launch" / "sim_operational.launch.py"
    desc = runpy.run_path(str(path))["generate_launch_description"]()
    include = next(x for x in desc.entities if isinstance(x, IncludeLaunchDescription))
    ctx = LaunchContext()
    ctx.launch_configurations["headless"] = headless
    assert dict(include.launch_arguments)["gz_args"].perform(ctx) == expected

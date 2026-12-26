"""Both LiDAR profiles must select the compiled ground classifier."""

from pathlib import Path
import runpy
from unittest.mock import patch

import pytest


@pytest.mark.parametrize("profile", ["lidar_sim", "perception_real"])
def test_native_ground_by_default(profile):
    path = Path(__file__).parents[1] / "launch" / f"{profile}.launch.py"
    with patch("launch_ros.actions.Node") as node, patch("launch.LaunchDescription"):
        runpy.run_path(str(path))["generate_launch_description"]()
    filters = [call.kwargs for call in node.call_args_list
               if call.kwargs["executable"] == "scan_ground_filter"]
    assert len(filters) == 1
    assert filters[0]["parameters"][0]["native_classifier"] is True
    params = filters[0]["parameters"][0]
    if profile == "lidar_sim":
        assert params["point_deskew"] is True
    else:
        from launch import LaunchContext
        noise = next(c.kwargs for c in node.call_args_list
                     if c.kwargs["executable"] == "scan_noise_filter")
        context = LaunchContext()
        context.launch_configurations["lidar_profile"] = "legacy"
        for value in (params["point_deskew"], params["ring_support"],
                      noise["parameters"][0]["ring_support"]):
            assert value.evaluate(context) is False
    projectors = [call.kwargs for call in node.call_args_list
                  if call.kwargs["executable"] == "pointcloud_to_laserscan_node"]
    assert len(projectors) == 1
    assert projectors[0]["parameters"][0]["scan_time"] == 0.1

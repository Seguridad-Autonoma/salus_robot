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

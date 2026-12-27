"""Verify profile forwarding and actual node selection without starting hardware."""
from pathlib import Path
import runpy
from unittest.mock import patch

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

SRC = Path(__file__).parents[2]


@pytest.mark.parametrize('profile', ['legacy', 'enhanced', 'typo'])
@pytest.mark.parametrize('package,launch', [
    ('bringup', 'real_mvp'), ('bringup', 'real_hardware'),
    ('hardware', 'rs16_real'), ('perception', 'perception_real')])
def test_rs16_profiles(package, launch, profile):
    path = SRC / f'salus_{package}' / 'launch' / f'{launch}.launch.py'
    context = LaunchContext()
    with patch('launch_ros.actions.Node') as nodes, patch('launch.LaunchDescription') as desc:
        runpy.run_path(str(path))['generate_launch_description']()
    actions = desc.call_args.args[0]
    arg, = [a for a in actions
            if isinstance(a, DeclareLaunchArgument) and a.name == 'lidar_profile']
    arg.execute(context)
    assert context.launch_configurations['lidar_profile'] == 'legacy'
    context.launch_configurations['lidar_profile'] = profile
    if profile == 'typo':
        with pytest.raises(RuntimeError):
            arg.execute(context)
        return
    arg.execute(context)
    if package == 'bringup':
        forwarded = [dict(a.launch_arguments)['lidar_profile'].perform(context)
                     for a in actions if isinstance(a, IncludeLaunchDescription)
                     and 'lidar_profile' in dict(a.launch_arguments)]
        assert forwarded == [profile] * (2 if launch == 'real_mvp' else 1)
    elif package == 'hardware':
        node, = nodes.call_args_list
        assert node.kwargs['executable'].perform(context) == (
            'salus_rs16_xyzirt' if profile == 'enhanced' else 'rslidar_sdk_node')
    else:
        params = {c.kwargs['name']: c.kwargs['parameters'][0] for c in nodes.call_args_list}
        for name, key in [('scan_ground_filter', 'point_deskew'),
                          ('scan_ground_filter', 'ring_support'),
                          ('scan_noise_filter', 'ring_support')]:
            assert params[name][key].evaluate(context) == (profile == 'enhanced')

"""The optional simulation guard must not override custom EKF inputs when off."""
import importlib.util
from pathlib import Path
from unittest.mock import patch

import pytest

launch = pytest.importorskip('launch')
pytest.importorskip('launch_ros')


def test_custom_ekf_topics_remain_authoritative_unless_active():
    path = Path(__file__).parents[1] / 'launch' / 'global_localization_sim.launch.py'
    spec = importlib.util.spec_from_file_location('gnss_guard_sim_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = launch.LaunchContext()
    context.launch_configurations.update({'global_ekf_params_file': '/tmp/custom.yaml',
                                          'use_sim_time': 'true'})
    for mode in ('off', 'shadow', 'active'):
        context.launch_configurations['gnss_guard_mode'] = mode
        with patch.object(module, 'Node') as node:
            module._build_global_ekf(context)
        parameters = node.call_args.kwargs['parameters']
        assert len(parameters) == (3 if mode == 'active' else 2)
        if mode == 'active':
            assert parameters[-1] == {'odom1': '/localization/gnss_guarded',
                                      'imu1': '/localization/heading_guarded'}

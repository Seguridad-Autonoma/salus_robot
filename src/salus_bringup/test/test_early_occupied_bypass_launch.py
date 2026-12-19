"""Check the real launch's early bypass setting reaches the existing route executor."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from unittest.mock import patch

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions

ROOT = Path(__file__).resolve().parents[3]
LAUNCHES = (
    ROOT / 'src/salus_bringup/launch/real_mvp.launch.py',
    ROOT / 'src/salus_navigation/launch/navigation_real.launch.py',
    ROOT / 'src/salus_navigation/launch/route_executor_real.launch.py',
)
ARG = 'early_occupied_bypass'


def load(path):
    spec = spec_from_file_location('early_bypass_test_launch', path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('selected', ['false', 'true'])
def test_early_bypass_is_an_explicit_boolean_forwarded_to_executor(selected, monkeypatch):
    monkeypatch.delenv("SALUS_EARLY_OCCUPIED_BYPASS", raising=False)
    context = LaunchContext()
    context.launch_configurations[ARG] = selected
    for path in LAUNCHES[:2]:
        description = load(path).generate_launch_description()
        declarations = [item for item in description.entities
                        if isinstance(item, DeclareLaunchArgument) and item.name == ARG]
        assert len(declarations) == 1
        assert perform_substitutions(LaunchContext(), declarations[0].default_value) == 'true'
        forwards = [dict(item.launch_arguments)[ARG] for item in description.entities
                    if isinstance(item, IncludeLaunchDescription)
                    and ARG in dict(item.launch_arguments)]
        assert len(forwards) == 1
        assert forwards[0].perform(context) == selected

    module = load(LAUNCHES[2])
    with patch.object(module, 'Node') as node:
        description = module.generate_launch_description()
    declarations = [item for item in description.entities
                    if isinstance(item, DeclareLaunchArgument) and item.name == ARG]
    assert len(declarations) == 1
    assert perform_substitutions(LaunchContext(), declarations[0].default_value) == 'true'
    parameters = node.call_args.kwargs['parameters'][0]
    assert parameters[ARG].evaluate(context) is (selected == 'true')


@pytest.mark.parametrize('selected', ['false', 'true'])
def test_real_profile_respects_service_environment(selected, monkeypatch):
    monkeypatch.setenv('SALUS_EARLY_OCCUPIED_BYPASS', selected)
    for path in LAUNCHES:
        description = load(path).generate_launch_description()
        declaration = next(item for item in description.entities
                           if isinstance(item, DeclareLaunchArgument) and item.name == ARG)
        assert perform_substitutions(LaunchContext(), declaration.default_value) == selected

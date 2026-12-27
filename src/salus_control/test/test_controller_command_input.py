import pytest

from salus_control.controller_server_node import validate_command_input_mode


def test_legacy_input_remains_valid_for_uart_and_simulation() -> None:
    assert validate_command_input_mode("legacy_cmd_vel", "uart") == "legacy_cmd_vel"
    assert (
        validate_command_input_mode("legacy_cmd_vel", "sim_gazebo")
        == "legacy_cmd_vel"
    )


def test_canonical_input_is_restricted_to_simulation() -> None:
    assert (
        validate_command_input_mode("canonical_vehicle_command", "sim_gazebo")
        == "canonical_vehicle_command"
    )
    with pytest.raises(ValueError, match="restricted to the sim_gazebo"):
        validate_command_input_mode("canonical_vehicle_command", "uart")


def test_unknown_input_mode_is_rejected_without_fallback() -> None:
    with pytest.raises(ValueError, match="command_input_mode"):
        validate_command_input_mode("automatic", "sim_gazebo")


@pytest.mark.parametrize("input_mode", ["legacy_cmd_vel", "canonical_vehicle_command"])
def test_remote_stop_stays_in_force_across_controller_ticks(input_mode: str) -> None:
    import json
    from unittest.mock import Mock

    from std_srvs.srv import Trigger
    from salus_control.control_logic import DesiredCommand
    from salus_control.controller_server_node import ControllerServerNode

    controller = Mock()
    controller._remote_stop_active = False
    controller._command_input_mode = input_mode
    controller._control_tick.side_effect = lambda: ControllerServerNode._control_tick(controller)
    response = ControllerServerNode._activate_remote_stop(
        controller, Trigger.Request(), Trigger.Response()
    )
    assert response.success
    assert controller._remote_stop_active is True
    assert controller._apply_to_controller.call_count == 1

    ControllerServerNode._control_tick(controller)
    assert controller._apply_to_controller.call_count == 2
    for call in controller._apply_to_controller.call_args_list:
        assert call.args == (DesiredCommand(False, True, 0.0, 0, 100),)
    status = json.loads(controller._status_pub.publish.call_args.args[0].data)
    assert status["source"] == "remote_stop"
    assert status["global_estop"] is True


def test_remote_stop_discards_commands_from_both_inputs() -> None:
    from unittest.mock import Mock

    from salus_interfaces.msg import CmdVelFinal, VehicleCommand
    from salus_control.controller_server_node import ControllerServerNode

    controller = Mock()
    controller._remote_stop_active = True
    previous = controller._auto_cmd
    ControllerServerNode._on_cmd_vel_final(controller, CmdVelFinal())
    ControllerServerNode._on_canonical_vehicle_command(controller, VehicleCommand())
    assert controller._auto_cmd is previous
    controller._canonical_consumer.ingest.assert_not_called()


@pytest.mark.parametrize("speed, accepted", [(0.0, True), (0.5, False), (None, False)])
def test_sim_rearm_requires_stopped_telemetry_and_clears_cached_command(speed, accepted):
    import time
    from types import SimpleNamespace
    from unittest.mock import Mock

    from std_srvs.srv import Trigger
    from salus_control.control_logic import safe_command
    from salus_control.controller_server_node import ControllerServerNode

    controller = Mock()
    controller._remote_stop_active = True
    controller._telemetry_stale_timeout_s = 0.5
    controller._client.get_latest_telemetry.return_value = SimpleNamespace(
        ready=True, estop_active=True, rx_monotonic_s=time.monotonic(), speed_mps=speed,
    )
    response = ControllerServerNode._rearm_remote_stop(
        controller, Trigger.Request(), Trigger.Response()
    )
    assert response.success is accepted
    assert controller._remote_stop_active is not accepted
    if accepted:
        assert controller._auto_cmd == safe_command()
        assert controller._auto_stamp_s == float("-inf")
        controller._canonical_consumer.clear.assert_called_once()
        controller._apply_to_controller.assert_called_once_with(safe_command())
    else:
        controller._apply_to_controller.assert_not_called()


def test_ota_open_requires_remote_stop_before_dispatch():
    from types import SimpleNamespace
    from salus_control.controller_server_node import ControllerServerNode
    from salus_control.rpy_esp32_comms.steering_wire import OTA_OPEN

    calls = []
    node = SimpleNamespace(
        _remote_stop_active=False,
        _client=SimpleNamespace(steering_transaction=lambda *a: (calls.append(a) or 12, None)),
    )
    request = SimpleNamespace(operation=OTA_OPEN, ticket=0, payload=b'abcd')
    dispatch = ControllerServerNode._steering_maintenance_request
    result = dispatch(node, request, SimpleNamespace())
    assert 'remote stop' in result.error and not calls
    node._remote_stop_active = True
    result = dispatch(node, request, SimpleNamespace())
    assert result.ok and result.pending and calls == [(0, OTA_OPEN, b'abcd')]

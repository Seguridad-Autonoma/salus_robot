"""Exercise both navigation entry points without launches or vehicle I/O."""
import pytest
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from salus_navigation import nav_command_server, route_executor_node


@pytest.mark.parametrize("module", [nav_command_server, route_executor_node])
@pytest.mark.parametrize("exit_kind", ["normal", "interrupt", "external", "unexpected"])
def test_navigation_shutdown(monkeypatch, module, exit_kind):
    def spin(executor):
        if exit_kind == "interrupt":
            raise KeyboardInterrupt
        if exit_kind == "external":
            executor.context.shutdown()
            raise ExternalShutdownException
        if exit_kind == "unexpected":
            raise RuntimeError("unexpected spin failure")

    monkeypatch.setattr(MultiThreadedExecutor, "spin", spin)
    args = ["--ros-args", "-p", "use_sim_time:=true"]
    if exit_kind == "unexpected":
        with pytest.raises(RuntimeError, match="unexpected spin failure"):
            module.main(args)
    else:
        module.main(args)
    assert not rclpy.ok()

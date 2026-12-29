import json
import math
from pathlib import Path

import pytest

from salus_interfaces.srv import CameraPtzState
from salus_web.protocol import parse_request, validate_request
from salus_web.ros_gateway import build_ros_request


def _request(payload):
    return validate_request(parse_request(payload))


def test_gateway_does_not_shadow_rclpy_node_client_storage() -> None:
    source = (Path(__file__).parents[1] / "salus_web" / "ros_gateway.py").read_text(
        encoding="utf-8"
    )
    assert "self._service_clients =" in source
    assert "self._clients =" not in source


def test_gateway_gps_subscription_uses_compatible_parameter_default() -> None:
    source = (Path(__file__).parents[1] / "salus_web" / "ros_gateway.py").read_text(
        encoding="utf-8"
    )
    assert 'self.declare_parameter("gps_fix_topic", "/gps/fix")' in source
    assert 'NavSatFix, "/gps/fix"' not in source
    subscription = source[source.index("NavSatFix,"):source.index("NavSatFix,") + 180]
    assert 'self.get_parameter("gps_fix_topic")' in subscription


def test_web_bridge_exposes_and_propagates_generic_gps_topic() -> None:
    root = Path(__file__).parents[2]
    source = (root / "salus_web" / "launch" / "web_bridge.launch.py").read_text(
        encoding="utf-8"
    )
    assert 'DeclareLaunchArgument("gps_fix_topic", default_value="/gps/fix")' in source


def test_web_bridge_exposes_read_only_rtk_source_catalog_config() -> None:
    root = Path(__file__).parents[2]
    source = (root / "salus_web" / "launch" / "web_bridge.launch.py").read_text(
        encoding="utf-8"
    )

    assert 'DeclareLaunchArgument(\n            "rtk_sources_config"' in source
    assert '"rtk_sources_config": LaunchConfiguration("rtk_sources_config")' in source
    assert '"gps_fix_topic": LaunchConfiguration("gps_fix_topic")' in source


def test_goal_mapping_preserves_arrays_and_auto_yaw() -> None:
    request = build_ros_request(_request({
        "op": "set_goal_ll",
        "waypoints": [{"lat": -31.0, "lon": -64.0}],
        "loop": False,
    }))
    assert list(request.lats) == [-31.0]
    assert list(request.lons) == [-64.0]
    assert math.isnan(request.yaws_deg[0])
    assert request.lat == -31.0
    assert request.loop is False


def test_route_mapping_keeps_roles_actions_and_options() -> None:
    request = build_ros_request(_request({
        "op": "set_route_ll",
        "waypoints": [
            {
                "lat": -31.0,
                "lon": -64.0,
                "yaw_deg": 20.0,
                "role": "home",
                "actions": [{"type": "brake_hold", "duration_s": 1.0}],
            }
        ],
        "loop": True,
        "leg_spacing_m": 3.0,
        "chunk_span_m": 30.0,
        "chunk_max_waypoints": 12,
    }))
    assert list(request.waypoint_roles) == ["home"]
    assert json.loads(request.waypoint_action_jsons[0])[0]["type"] == "brake_hold"
    assert request.loop is True
    assert request.leg_spacing_m == 3.0
    assert request.chunk_max_waypoints == 12
    assert request.auto_yaw_policy == "route_tangent"


def test_route_mapping_uses_physically_characterized_multi_pose_defaults() -> None:
    request = build_ros_request(_request({
        "op": "set_route_ll",
        "waypoints": [
            {"lat": -31.0, "lon": -64.0},
            {"lat": -31.1, "lon": -64.1, "yaw_deg": 25.0},
        ],
    }))

    assert request.leg_spacing_m == 35.0
    assert request.chunk_span_m == 120.0
    assert request.chunk_max_waypoints == 5
    assert math.isnan(request.yaws_deg[0])
    assert request.yaws_deg[1] == 25.0


def test_patrol_mapping_matches_cockpit_nested_shape() -> None:
    request = build_ros_request(_request({
        "op": "set_patrol_ll",
        "patrol_mission": {
            "loop_waypoints": [
                {"lat": -31.0, "lon": -64.0},
                {"lat": -31.1, "lon": -64.1},
            ],
            "home_waypoint": {"lat": -31.2, "lon": -64.2, "yaw_deg": 90.0},
            "return_waypoints": [],
            "depart_waypoints": [{"lat": -31.15, "lon": -64.15}],
            "depart_entry_loop_index": 1,
        },
    }))
    assert list(request.loop_lats) == [-31.0, -31.1]
    assert request.home_yaw_deg == 90.0
    assert request.depart_entry_loop_index == 1
    assert list(request.depart_lons) == [-64.15]
    assert all(math.isnan(value) for value in request.loop_yaws_deg)
    assert math.isnan(request.depart_yaws_deg[0])


def test_camera_mapping_preserves_optional_axis_contract() -> None:
    request = build_ros_request(_request({
        "op": "camera_ptz_move", "relative": True, "pan_deg": 15.0,
    }))
    assert request.relative is True
    assert request.apply_pan is True
    assert request.apply_tilt is False
    assert request.apply_zoom is False

    save = build_ros_request(_request({
        "op": "camera_ptz_set_preset", "preset": "home", "save_zoom": True,
    }))
    assert save.preset == "home"
    assert save.save_zoom is True

    state = build_ros_request(_request({"op": "get_camera_ptz_state"}))
    assert isinstance(state, CameraPtzState.Request)


def test_required_camera_round_trip_precedes_websocket_listen() -> None:
    root = Path(__file__).parents[2]
    gateway = (root / "salus_web" / "salus_web" / "ros_gateway.py").read_text(
        encoding="utf-8"
    )
    bridge = (root / "salus_web" / "salus_web" / "web_bridge_node.py").read_text(
        encoding="utf-8"
    )
    web_launch = (root / "salus_web" / "launch" / "web_bridge.launch.py").read_text(
        encoding="utf-8"
    )
    integration = (
        root / "salus_bringup" / "launch" / "integration_sim.launch.py"
    ).read_text(encoding="utf-8")

    assert "async def wait_for_required_service(" in gateway
    assert '"required_service_startup_timeout_s", 20.0' in gateway
    required = gateway[
        gateway.index("    async def wait_for_required_service("):
        gateway.index("    async def _call(")
    ]
    assert "discovery_deadline" in required
    assert "asyncio.wait_for(future, self._service_timeout_s)" in required
    assert "remaining_s" not in required
    assert '"require_camera_service", False' in gateway
    preflight = bridge.index("await node.wait_for_required_service(")
    listen = bridge.index("await server.start()")
    assert preflight < listen
    assert '"require_camera_service", default_value="false"' in web_launch
    assert '"require_camera_service": launch_camera' in integration
def test_camera_auxiliary_requests_preserve_lens_and_stop_command():
    from salus_interfaces.srv import CameraFeatures
    light = build_ros_request(_request({"op": "camera_light", "lens": "mobile",
                                        "enabled": True}))
    assert light.command == CameraFeatures.Request.LIGHT
    assert light.lens == "mobile" and light.enabled
    stop = build_ros_request(_request({"op": "camera_sweep", "enabled": False}))
    assert stop.command == CameraFeatures.Request.SWEEP_STOP
    assert not stop.use_sweep_range
    start = build_ros_request(_request({"op": "camera_sweep", "enabled": True,
                                       "sweep_min_deg": -25, "sweep_max_deg": 40}))
    assert start.command == CameraFeatures.Request.SWEEP_START
    assert start.use_sweep_range and (start.sweep_min_deg, start.sweep_max_deg) == (-25, 40)
    state = build_ros_request(_request({"op": "get_camera_features"}))
    assert state.command == CameraFeatures.Request.STATE


def test_remote_stop_reports_controller_acceptance_and_disabled_state() -> None:
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock

    from std_srvs.srv import Trigger
    from salus_web.ros_gateway import CockpitRosGateway

    request = _request({"op": "activate_remote_stop", "client_req_id": "stop"})
    for enabled, accepted, code in [
        (False, False, "REMOTE_STOP_UNAVAILABLE"),
        (True, False, "REMOTE_STOP_REJECTED"),
        (True, True, None),
    ]:
        call = AsyncMock(return_value=Trigger.Response(success=accepted, message="controller response"))
        async def scenario():
            from unittest.mock import Mock

            started = asyncio.Event()
            release = asyncio.Event()

            async def cancel():
                started.set()
                await release.wait()
                return {"cancel_route": "SERVICE_TIMEOUT"}

            gateway = SimpleNamespace(
                _remote_stop_enabled=enabled, _call=call,
                _remote_stop_transition=asyncio.Lock(),
                _remote_stop_cancellation=None,
                _remote_stop_status=lambda: "stopping",
                _remote_stop_cancel_task=None, _cancel_remote_stop_motion=AsyncMock(side_effect=cancel),
                _emit=Mock(),
            )
            gateway._finish_remote_stop_cancellation = lambda: (
                CockpitRosGateway._finish_remote_stop_cancellation(gateway)
            )
            gateway._start_remote_stop_cancellation = lambda: (
                CockpitRosGateway._start_remote_stop_cancellation(gateway)
            )
            gateway._dispatch_remote_stop = lambda request: (
                CockpitRosGateway._dispatch_remote_stop(gateway, request)
            )
            response, = await CockpitRosGateway.dispatch(gateway, request)
            assert response["ok"] is accepted
            assert response["client_req_id"] == "stop"
            assert response.get("error_code") == code
            if not enabled:
                call.assert_not_awaited()
            else:
                call.assert_awaited_once_with("activate_remote_stop", Trigger.Request())
            if not accepted:
                assert gateway._remote_stop_cancel_task is None
                return

            await asyncio.wait_for(started.wait(), 1)
            assert gateway._remote_stop_cancellation == {"status": "pending"}
            assert not gateway._remote_stop_cancel_task.done()
            gateway._emit.assert_not_called()
            retry, = await CockpitRosGateway.dispatch(gateway, request)
            assert retry["ok"] is True
            release.set()
            await gateway._remote_stop_cancel_task
            gateway._cancel_remote_stop_motion.assert_awaited_once()
            gateway._emit.assert_called_once_with({
                "op": "remote_stop_cancellation",
                "status": "failed",
                "cancellation_failures": {"cancel_route": "SERVICE_TIMEOUT"},
            })

        asyncio.run(scenario())


def test_remote_stop_cancels_producers_before_final_goal_even_after_timeout():
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock

    from salus_web.ros_gateway import CockpitRosGateway, RosGatewayError

    success = SimpleNamespace(ok=True)
    call = AsyncMock(side_effect=[
        RosGatewayError("SERVICE_TIMEOUT", "patrol timeout"), success, success, success,
    ])
    failures = asyncio.run(CockpitRosGateway._cancel_remote_stop_motion(
        SimpleNamespace(_call=call),
    ))
    assert failures == {"cancel_patrol": "SERVICE_TIMEOUT"}
    assert [entry.args[0] for entry in call.await_args_list] == [
        "cancel_patrol", "cancel_route", "cancel_goal", "set_manual_mode",
    ]
    assert call.await_args_list[-1].args[1].enabled is False


def test_rearm_rechecks_navigation_and_requires_its_terminal_state():
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock

    from salus_interfaces.srv import GetNavState, GetPatrolMissionState, GetRouteMissionState
    from std_srvs.srv import Trigger
    from salus_web.ros_gateway import CockpitRosGateway

    async def scenario():
        nav = GetNavState.Response(ok=True, goal_active=True)
        async def call(operation, _request):
            return {
                "get_nav_state": nav,
                "get_route_state": GetRouteMissionState.Response(ok=True),
                "get_patrol_state": GetPatrolMissionState.Response(ok=True),
                "rearm_remote_stop": Trigger.Response(success=True),
            }[operation]
        gateway = SimpleNamespace(
            _remote_stop_enabled=True, _remote_stop_active=True,
            _remote_stop_cancellation={"status": "completed"},
            _remote_stop_status=lambda: "rearm_available",
            _remote_stop_transition=asyncio.Lock(), _call=AsyncMock(side_effect=call),
        )
        request = _request({"op": "rearm_remote_stop"})
        rejected = await CockpitRosGateway._dispatch_remote_stop(gateway, request)
        assert rejected["error_code"] == "MOTION_NOT_NEUTRAL"
        assert all(entry.args[0] != "rearm_remote_stop" for entry in gateway._call.await_args_list)
        nav.goal_active = False
        accepted = await CockpitRosGateway._dispatch_remote_stop(gateway, request)
        assert accepted["ok"]
        assert not gateway._remote_stop_active

    asyncio.run(scenario())


def test_remote_stop_reports_brake_and_standstill_independently():
    import threading
    import time
    from types import SimpleNamespace

    from salus_web.ros_gateway import CockpitRosGateway

    drive = {
        "fresh": True, "ready": True, "estop": True, "brake_applied_pct": 0,
        "speed_valid": True, "speed_mps_measured": 0.4,
    }
    gateway = SimpleNamespace(
        _remote_stop_active=True, _cache={"drive_telemetry": drive},
        _lock=threading.Lock(), _drive_telemetry_received_at=time.monotonic(),
        _remote_stop_cancellation={"status": "pending"},
    )
    assert CockpitRosGateway._remote_stop_status(gateway) == "stopping"
    drive["brake_applied_pct"] = 100
    assert CockpitRosGateway._remote_stop_status(gateway) == "braking"
    drive["speed_mps_measured"] = 0.0
    assert CockpitRosGateway._remote_stop_status(gateway) == "stopped"
    gateway._remote_stop_cancellation["status"] = "completed"
    assert CockpitRosGateway._remote_stop_status(gateway) == "rearm_available"
    gateway._drive_telemetry_received_at -= 2
    assert CockpitRosGateway._remote_stop_status(gateway) == "unknown"


def test_resume_remote_link_rolls_back_a_partial_release():
    import asyncio
    import threading
    import time
    from types import SimpleNamespace
    from unittest.mock import AsyncMock

    from salus_interfaces.srv import GetNavState, GetRouteMissionState
    from std_srvs.srv import Trigger
    from salus_web.ros_gateway import CockpitRosGateway, RosGatewayError

    async def scenario():
        success = Trigger.Response(success=True)
        call = AsyncMock(side_effect=[
            GetNavState.Response(ok=True),
            GetRouteMissionState.Response(ok=True, paused=True),
            success, success, Trigger.Response(message="patrol unavailable"), success,
        ])
        gateway = SimpleNamespace(
            _remote_link_enabled=True, _remote_link_paused=True,
            _remote_stop_enabled=False, _remote_stop_active=False,
            _remote_link_lock=asyncio.Lock(), _remote_link_status=lambda: "resume_available",
            _lock=threading.Lock(), _drive_telemetry_received_at=time.monotonic(),
            _cache={"drive_telemetry": {
                "ready": True, "fresh": True, "speed_valid": True, "speed_mps_measured": 0.0,
            }},
            _call=call,
        )
        request = _request({"op": "resume_remote_link", "client_req_id": "resume-1"})
        with pytest.raises(RosGatewayError, match="patrol unavailable"):
            await CockpitRosGateway._resume_remote_link(gateway, request)
        assert [entry.args[0] for entry in call.await_args_list] == [
            "get_nav_state", "get_route_state", "set_remote_link_paused",
            "release_remote_link_nav", "resume_remote_link_patrol", "set_remote_link_paused",
        ]
        assert not call.await_args_list[2].args[1].data
        assert call.await_args_list[-1].args[1].data

    asyncio.run(scenario())


@pytest.mark.parametrize("route_paused, patrol_phase", [(False, "idle"), (True, "idle"), (False, "paused")])
def test_reconnect_only_releases_idle_missions(route_paused, patrol_phase):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock

    from salus_interfaces.srv import GetNavState, GetPatrolMissionState, GetRouteMissionState
    from std_srvs.srv import Trigger
    from salus_web.ros_gateway import CockpitRosGateway

    async def scenario():
        success = Trigger.Response(success=True)
        call = AsyncMock(side_effect=[
            GetNavState.Response(ok=True),
            GetRouteMissionState.Response(ok=True, paused=route_paused),
            GetPatrolMissionState.Response(ok=True, phase=patrol_phase),
            success, success, success, success,
        ])
        gateway = SimpleNamespace(
            _remote_link_enabled=True, _remote_link_lock=asyncio.Lock(),
            _remote_link_status=lambda: "resume_available", _call=call,
        )
        await CockpitRosGateway.recover_idle_remote_link(gateway)
        operations = [entry.args[0] for entry in call.await_args_list]
        assert operations[:3] == ["get_nav_state", "get_route_state", "get_patrol_state"]
        if route_paused or patrol_phase == "paused":
            assert len(operations) == 3
        else:
            assert operations[3:] == [
                "set_remote_link_paused", "release_idle_link_patrol", "release_idle_link_route",
                "release_remote_link_nav",
            ]

    asyncio.run(scenario())


def test_guard_projection_excludes_stale_shadow_and_incomplete_reports():
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from salus_web.ros_gateway import gnss_guard_payload

    report = DiagnosticArray()
    report.header.stamp.sec = 10
    values = {"mode": "active", "state": "WAIT_HEADING", "route_ready": "False",
              "pause_latched": "False", "unrelated": "hidden"}
    entry = DiagnosticStatus(name="salus/gnss_guard")
    report.status = [DiagnosticStatus(name="other"), entry]
    for mode in ("shadow", "active"):
        values["mode"] = mode
        entry.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        if mode == "shadow":
            assert gnss_guard_payload(report, 10.1) is None
    assert gnss_guard_payload(report, 10.1) == {
        "state": "WAIT_HEADING", "route_ready": False, "pause_latched": False,
        "reverse_pending": False, "heading_confirmed": False,
        "visual_course_deg": None, "rtk_float": False, "visual_propagated": False,
    }
    entry.values.extend([KeyValue(key="rtk_quality", value="4"),
                         KeyValue(key="visual_course_deg", value="1.4")])
    assert gnss_guard_payload(report, 10.1)["visual_course_deg"] == 1.4
    entry.values.append(KeyValue(key="visual_propagated", value="True"))
    assert gnss_guard_payload(report, 10.1)["visual_propagated"]
    entry.values.extend([KeyValue(key="heading_confirmed", value="True"),
                         KeyValue(key="state", value="TRACKING"),
                         KeyValue(key="route_ready", value="True")])
    assert not gnss_guard_payload(report, 10.1)["heading_confirmed"]
    entry.values.append(KeyValue(key="float_navigation", value="True"))
    assert gnss_guard_payload(report, 10.1)["heading_confirmed"]
    entry.values.append(KeyValue(key="reverse_requested", value="True"))
    assert not gnss_guard_payload(report, 10.1)["heading_confirmed"]
    assert not gnss_guard_payload(report, 10.1)["visual_propagated"]
    assert gnss_guard_payload(report, 10.1)["visual_course_deg"] is None
    assert gnss_guard_payload(report, 10.51) is None
    assert gnss_guard_payload(report, 9.) is None
    entry.values = entry.values[:2]
    assert gnss_guard_payload(report, 10.) is None


@pytest.mark.parametrize("profile", ["compact", "full"])
def test_silent_guard_explicitly_clears_cached_readiness(profile):
    from threading import Lock
    from types import SimpleNamespace
    from salus_web.ros_gateway import CockpitRosGateway

    updates = []
    gateway = SimpleNamespace(
        _cache={"gnss_guard": {"route_ready": True}}, _lock=Lock(),
        _telemetry_profile=profile, _guard_deadline=-1.,
        _compact_policy=SimpleNamespace(due=lambda: False),
        _on_cached_telemetry_change=lambda: updates.append(gateway._cache.copy()),
    )
    CockpitRosGateway._on_compact_telemetry_timer(gateway)
    CockpitRosGateway._on_compact_telemetry_timer(gateway)
    assert updates == [{"gnss_guard": None}]


def test_guard_audit_records_edges_even_with_unchanged_display():
    from threading import Lock
    from types import SimpleNamespace
    from unittest.mock import Mock
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from salus_web.ros_gateway import CockpitRosGateway

    gateway = SimpleNamespace(
        _cache={}, _lock=Lock(), _history=Mock(), _on_cached_telemetry_change=Mock(),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)))
    report = DiagnosticArray()
    report.header.stamp.sec = 10
    row = DiagnosticStatus(name="salus/gnss_guard")
    report.status = [row]
    fields = dict(mode="active", state="DEGRADED", pause_latched="False",
                  route_ready="False", rtk_quality="4", episode_ns="200")
    for event in ("START", "REJECT"):
        fields["float_event"] = event
        row.values = [KeyValue(key=k, value=v) for k, v in fields.items()]
        CockpitRosGateway._on_gnss_guard(gateway, report)
    gateway._on_cached_telemetry_change.assert_called_once()
    gateway._history.observe_float.assert_called_with(fields, 10_000_000_000)
    report.header.stamp.sec = 8
    CockpitRosGateway._on_gnss_guard(gateway, report)
    assert gateway._history.observe_float.call_count == 2

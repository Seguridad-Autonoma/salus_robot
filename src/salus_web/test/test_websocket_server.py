import asyncio
import json

import pytest
import websockets

from salus_web.operator_guard import OperatorControlGuard
from salus_web.operator_lease import OperatorLease
from salus_web.protocol import ack
from salus_web.websocket_server import (
    ClientOutbox,
    CockpitWebSocketServer,
    SlowClientError,
    _json_safe,
)


class FakeGateway:
    def __init__(self):
        self.dispatched = []

    async def initial_state(self):
        return {
            "op": "state", "ok": True, "connected": True,
            "control_locked": True, "control_lock_reason": "STARTUP_LOCKED",
        }

    async def dispatch(self, request):
        self.dispatched.append(request)
        if request.op == "get_state":
            return [{
                "op": "state",
                "ok": True,
                "connected": True,
                "client_req_id": request.request_id,
                "control_locked": True,
                "control_lock_reason": "STARTUP_LOCKED",
            }]
        if request.op == "get_nav_snapshot":
            return [{
                "op": "nav_snapshot",
                "ok": True,
                "client_req_id": request.request_id,
                "image_base64": "snapshot",
            }]
        return [ack(request, ok=True)]


async def _outbox_scenario() -> None:
    outbox = ClientOutbox(2)
    await outbox.put({"op": "state", "value": 1})
    await outbox.put({"op": "state", "value": 2})
    assert await outbox.get() == {"op": "state", "value": 2}
    await outbox.put({"op": "ack", "request": "one"})
    await outbox.put({"op": "ack", "request": "two"})
    with pytest.raises(SlowClientError):
        await outbox.put({"op": "ack", "request": "three"})


def test_outbox_coalesces_state_and_protects_acknowledgements() -> None:
    asyncio.run(_outbox_scenario())


def test_non_finite_ros_values_are_degraded_before_json_encoding() -> None:
    assert _json_safe({"valid": 1.0, "missing": float("nan")}) == {
        "valid": 1.0,
        "missing": None,
    }


async def _receive_until(socket, predicate, limit=8):
    for _ in range(limit):
        message = json.loads(await asyncio.wait_for(socket.recv(), 2.0))
        if predicate(message):
            return message
    raise AssertionError("expected WebSocket message was not received")


async def _server_scenario() -> None:
    guard = OperatorControlGuard(
        enabled=True,
        heartbeat_timeout_s=2.5,
        initially_locked=True,
        clock=asyncio.get_running_loop().time,
    )
    server = CockpitWebSocketServer(
        FakeGateway(), OperatorLease(guard), host="127.0.0.1", port=0
    )
    await server.start()
    port = server._server.sockets[0].getsockname()[1]
    try:
        async with websockets.connect(f"ws://127.0.0.1:{port}") as first:
            initial = json.loads(await asyncio.wait_for(first.recv(), 2.0))
            assert initial["control_locked"] is True

            await first.send(json.dumps({
                "op": "activate_remote_stop", "client_req_id": "stop-locked",
            }))
            stop_ack = await _receive_until(
                first, lambda item: item.get("client_req_id") == "stop-locked"
            )
            assert stop_ack["ok"] is True


            await first.send("{")
            invalid = json.loads(await asyncio.wait_for(first.recv(), 2.0))
            assert invalid["error_code"] == "invalid_json"

            await first.send(json.dumps({
                "op": "set_control_lock",
                "client_req_id": "unlock-1",
                "locked": False,
            }))
            unlocked = await _receive_until(
                first, lambda item: item.get("request") == "set_control_lock"
            )
            assert unlocked["ok"] is True
            assert unlocked["control_owner"] is True
            unlocked_telemetry = await _receive_until(
                first,
                lambda item: item.get("op") == "nav_telemetry"
                and item.get("control_locked") is False,
            )
            assert unlocked_telemetry["control_owner"] is True

            await first.send(json.dumps({
                "op": "get_state",
                "client_req_id": "state-after-unlock",
            }))
            unlocked_state = await _receive_until(
                first, lambda item: item.get("client_req_id") == "state-after-unlock"
            )
            assert unlocked_state["control_locked"] is False
            assert unlocked_state["control_lock_reason"] == ""
            assert unlocked_state["control_owner"] is True

            async with websockets.connect(f"ws://127.0.0.1:{port}") as second:
                second_initial = json.loads(await asyncio.wait_for(second.recv(), 2.0))
                assert second_initial["control_owner_present"] is True
                assert second_initial["control_owner"] is False
                await server.broadcast({"op": "nav_telemetry", "sequence": 17})
                for socket, owns_control in ((first, True), (second, False)):
                    frame = await _receive_until(socket, lambda msg: msg.get("sequence") == 17)
                    assert frame["control_owner"] is owns_control
                    assert frame["control_owner_present"] is True
                await second.send(json.dumps({
                    "op": "set_goal_ll",
                    "client_req_id": "goal-2",
                    "waypoints": [{"lat": -31.0, "lon": -64.0}],
                }))
                rejected = await _receive_until(
                    second, lambda item: item.get("client_req_id") == "goal-2"
                )
                assert rejected["error_code"] == "CONTROL_OWNED"
                await second.send(json.dumps({
                    "op": "activate_remote_stop", "client_req_id": "stop-without-lease",
                }))
                stop_ack = await _receive_until(
                    second, lambda item: item.get("client_req_id") == "stop-without-lease"
                )
                assert stop_ack["ok"] is True
    finally:
        await server.stop()


def test_real_websocket_transport_correlates_and_enforces_lease() -> None:
    asyncio.run(asyncio.wait_for(_server_scenario(), 8.0))


async def _nav_live_scenario() -> None:
    guard = OperatorControlGuard(
        enabled=True,
        heartbeat_timeout_s=2.5,
        initially_locked=True,
        clock=asyncio.get_running_loop().time,
    )
    lease = OperatorLease(guard)
    gateway = FakeGateway()
    server = CockpitWebSocketServer(gateway, lease, host="127.0.0.1", port=0)
    await server.start()
    port = server._server.sockets[0].getsockname()[1]
    try:
        async with websockets.connect(f"ws://127.0.0.1:{port}") as normal:
            await normal.recv()
            await normal.send(json.dumps({
                "op": "set_control_lock",
                "client_req_id": "normal-unlock",
                "locked": False,
            }))
            await _receive_until(normal, lambda item: item.get("request") == "set_control_lock")
            await _receive_until(normal, lambda item: item.get("op") == "nav_telemetry")

            async with websockets.connect(f"ws://127.0.0.1:{port}/?client=nav-live") as nav_live:
                initial = json.loads(await asyncio.wait_for(nav_live.recv(), 2.0))
                assert initial["op"] == "state" and initial["read_only"]

                await server.broadcast({"op": "scan_preview", "ranges": [1.0]})
                await server.broadcast({"op": "nav_telemetry", "speed_mps": 1.0})
                with pytest.raises(asyncio.TimeoutError):
                    await asyncio.wait_for(nav_live.recv(), 0.1)
                first_preview = await _receive_until(normal, lambda item: item.get("op") == "scan_preview")
                assert first_preview["ranges"] == [1.0]
                await _receive_until(normal, lambda item: item.get("op") == "nav_telemetry")

                await nav_live.send(json.dumps({
                    "op": "get_nav_snapshot",
                    "client_req_id": "snapshot-1",
                }))
                snapshot = await _receive_until(
                    nav_live, lambda item: item.get("client_req_id") == "snapshot-1"
                )
                assert snapshot["op"] == "nav_snapshot"
                assert snapshot["ok"] is True

                for operation, request_id in (
                    ("set_control_lock", "nav-lock"),
                    ("cancel_goal", "nav-cancel"),
                    ("brake", "nav-brake"),
                    ("activate_remote_stop", "nav-stop"),
                ):
                    fields = {"locked": False} if operation == "set_control_lock" else {}
                    await nav_live.send(json.dumps({
                        "op": operation,
                        "client_req_id": request_id,
                        **fields,
                    }))
                    rejected = await _receive_until(
                        nav_live, lambda item, request_id=request_id:
                        item.get("client_req_id") == request_id
                    )
                    assert rejected["error_code"] == "NAV_LIVE_READ_ONLY"
                assert lease.state_for("__test__").owner_present is True
                assert [request.op for request in gateway.dispatched].count(
                    "get_nav_snapshot"
                ) == 1
                assert not any(
                    request.op in {"set_control_lock", "cancel_goal", "brake", "activate_remote_stop"}
                    for request in gateway.dispatched
                )

                await server.broadcast({"op": "scan_preview", "ranges": [2.0]})
                preview = await _receive_until(normal, lambda item: item.get("op") == "scan_preview")
                assert preview["ranges"] == [2.0]
    finally:
        await server.stop()


def test_nav_live_is_read_only_and_does_not_receive_unsolicited_broadcasts() -> None:
    asyncio.run(asyncio.wait_for(_nav_live_scenario(), 8.0))


def test_shared_routes_are_available_to_two_locked_operators_and_emit_changes(tmp_path):
    from salus_web.route_repository import RouteError, RouteRepository

    class RouteGateway(FakeGateway):
        async def dispatch(self, request):
            try:
                return [ack(request, ok=True, **RouteRepository(tmp_path / "routes.json").dispatch(
                    request.op, request.fields))]
            except RouteError as exc:
                return [ack(request, ok=False, error=str(exc), error_code=exc.code)]

    async def scenario():
        guard = OperatorControlGuard(enabled=True, heartbeat_timeout_s=2.5,
                                     initially_locked=True, clock=asyncio.get_running_loop().time)
        server = CockpitWebSocketServer(RouteGateway(), OperatorLease(guard), host="127.0.0.1", port=0)
        await server.start()
        port = server._server.sockets[0].getsockname()[1]
        try:
            async with websockets.connect(f"ws://127.0.0.1:{port}") as first, \
                    websockets.connect(f"ws://127.0.0.1:{port}") as second:
                await first.recv(); await second.recv()
                await first.send(json.dumps({"op": "save_route", "client_req_id": "create",
                    "name": "Compartida", "document": {"waypoints": [{"x": -31., "y": -64.}], "loopRoute": False}}))
                created = await _receive_until(first, lambda m: m.get("client_req_id") == "create")
                assert created["ok"] is True
                await _receive_until(second, lambda m: m.get("op") == "routes_changed")
                route = created["route"]
                await second.send(json.dumps({"op": "get_route", "id": route["id"], "client_req_id": "read"}))
                loaded = await _receive_until(second, lambda m: m.get("client_req_id") == "read")
                assert loaded["route"] == route
                await second.send(json.dumps({"op": "save_route", "id": route["id"], "expected_revision": 1,
                    "name": route["name"], "document": route["document"], "client_req_id": "update"}))
                updated = await _receive_until(second, lambda m: m.get("client_req_id") == "update")
                assert updated["route"]["revision"] == 2
                await _receive_until(first, lambda m: m.get("op") == "routes_changed")
                await first.send(json.dumps({"op": "delete_route", "id": route["id"],
                                             "expected_revision": 1, "client_req_id": "stale"}))
                stale = await _receive_until(first, lambda m: m.get("client_req_id") == "stale")
                assert stale["error_code"] == "ROUTE_CONFLICT"
        finally:
            await server.stop()
    asyncio.run(scenario())


def test_shared_scan_encoding_and_listener_lifetime(monkeypatch):
    from salus_web import websocket_server as transport

    encoded = []
    original = transport._encode

    def count(payload):
        if payload.get("op") == "scan_preview":
            encoded.append(payload["ranges"][0])
        return original(payload)

    monkeypatch.setattr(transport, "_encode", count)

    async def exercise():
        guard = OperatorControlGuard(
            enabled=True, heartbeat_timeout_s=5.0, initially_locked=True,
            clock=asyncio.get_running_loop().time,
        )
        server = CockpitWebSocketServer(
            FakeGateway(), OperatorLease(guard), host="127.0.0.1", port=0,
        )
        await server.start()
        uri = "ws://127.0.0.1:%s" % server._server.sockets[0].getsockname()[1]
        try:
            async with websockets.connect(uri + "/?client=nav-live") as live:
                await live.recv()
                assert not server.has_broadcast_listeners()
                async with websockets.connect(uri) as first, websockets.connect(uri) as second:
                    await first.recv()
                    await second.recv()
                    assert server.has_broadcast_listeners()
                    for value in (1., 2.):
                        await asyncio.to_thread(server.broadcast_from_thread, {
                            "op": "scan_preview", "ranges": [value, float("inf")],
                        })
                        for socket in (first, second):
                            frame = await asyncio.wait_for(socket.recv(), 2)
                            assert json.loads(frame)["ranges"] == [value, None]
                    assert encoded == [1., 2.]
                for _ in range(100):
                    if not server.has_broadcast_listeners():
                        break
                    await asyncio.sleep(.01)
                assert not server.has_broadcast_listeners()
                async with websockets.connect(uri) as again:
                    assert json.loads(await again.recv())["op"] == "state"
                    assert server.has_broadcast_listeners()
        finally:
            await server.stop()
        assert not server.has_broadcast_listeners()

    asyncio.run(exercise())


def test_recording_disk_recovery_over_cockpit_websocket(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from salus_web import recordings
    from salus_web.ros_gateway import CockpitRosGateway

    class RecordingGateway(FakeGateway):
        _remote_stop_enabled = False
        dispatch = CockpitRosGateway.dispatch

    gateway = RecordingGateway()
    manager = recordings.Recordings({"state_file": str(tmp_path / "state.json"),
                                     "root": str(tmp_path / "videos")})
    gateway._recordings = manager
    usage = SimpleNamespace(free=0)
    monkeypatch.setattr(recordings.shutil, "disk_usage", lambda _: usage)

    async def scenario():
        guard = OperatorControlGuard(enabled=True, heartbeat_timeout_s=2.5,
                                     initially_locked=True, clock=asyncio.get_running_loop().time)
        server = CockpitWebSocketServer(gateway, OperatorLease(guard), host="127.0.0.1", port=0)
        await server.start()
        port = server._server.sockets[0].getsockname()[1]
        try:
            async with websockets.connect(f"ws://127.0.0.1:{port}") as ws:
                await ws.recv()

                async def request(op, key, **fields):
                    await ws.send(json.dumps(dict(op=op, client_req_id=key, **fields)))
                    return await _receive_until(ws, lambda m: m.get("client_req_id") == key)

                await request("set_control_lock", "unlock", locked=False)
                manager.maintain_disk()
                start = await request("recordings_start", "start")
                assert start["ok"] and start["manual"] and not start["disk_ok"]
                usage.free = 20 * 1024**3
                manager.maintain_disk()
                status = await request("recordings_status", "status")
                assert status["ok"] and status["disk_ok"] and status["manual"]
                assert not any(camera["recording"] for camera in status["cameras"])
                stop = await request("recordings_stop", "stop")
                assert stop["ok"] and not stop["manual"]
        finally:
            await server.stop()

    asyncio.run(asyncio.wait_for(scenario(), 8.0))

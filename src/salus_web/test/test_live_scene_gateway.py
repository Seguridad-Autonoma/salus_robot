import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock

from salus_interfaces.srv import GetNavScene
from salus_web.protocol import parse_request
from salus_web.ros_gateway import CockpitRosGateway


def test_live_scene_is_opt_in_and_correlated():
    service = SimpleNamespace(_call=AsyncMock(return_value=GetNavScene.Response(
        ok=True, scene_json='{"version":1}')))
    request = parse_request(dict(op="get_nav_snapshot", format="layers-v1",
                                 route_revision="f"*24, client_req_id="frame"))
    response = asyncio.run(CockpitRosGateway._snapshot(service, request))
    assert response["scene"]["version"] == 1
    assert response["client_req_id"] == "frame"
    op, req = service._call.await_args.args
    assert op == "get_nav_scene" and req.route_revision == "f"*24
    service._call.return_value = GetNavScene.Response(ok=False, error="STALE_LOCAL_COSTMAP")
    error = asyncio.run(CockpitRosGateway._snapshot(service, request))
    assert not error["ok"] and "scene" not in error

from dataclasses import replace

import pytest

from salus_navigation.blocked_waypoint import passage_guides
from salus_navigation.path_health import CostmapView
from salus_navigation.route_model import RouteWaypoint


def passage(row):
    return CostmapView(.25, 80, 80, -10., -10., 10.,
                       bytes(row((i // 80 - 40 + .5) * .25) for i in range(6400)))


@pytest.mark.parametrize("side", [-1, 1])
def test_center_bounded_opening_without_changing_checkpoint(side):
    point = RouteWaypoint(0., 0., 0., 2, map_x=0., map_y=0.)
    grid = passage(lambda y: 254 if -.5 <= y*side < .5 or y*side >= 2.5 else 0)
    guide = passage_guides(grid, point)
    assert guide[0] == pytest.approx((-4., 1.5 * side))
    assert guide[1] == pytest.approx((4., 1.5 * side))
    assert point.key and point.map_y == 0.


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("cost", [253, 254, 255])
def test_passage_checks_access_before_choosing_nearest_strip(side, cost):
    point = RouteWaypoint(0., 0., 0., 2, map_x=0., map_y=0.)
    grid = passage(lambda y: 254 if abs(y) < .5 or not -3. < y*side < 2.5 else 0)
    assert passage_guides(grid, point)[0] == pytest.approx((-4., 1.5 * side))

    # An obstacle just before the first guide lies outside the parallel strip.
    cells = bytearray(grid.data)
    col = int((-5. - grid.origin_x) / grid.resolution)

    def block_access(y):
        row = int((y - grid.origin_y) / grid.resolution)
        cells[row * grid.width + col] = cost
        return passage_guides(replace(grid, data=bytes(cells)), point)

    assert block_access(1.5 * side) == ((-4., -1.75 * side), (4., -1.75 * side))
    assert block_access(-1.75 * side) is None


@pytest.mark.parametrize("cost", [0, 100, 254, 255])
def test_no_guide_for_open_space_unknown_closed_or_too_narrow(cost):
    point = RouteWaypoint(0., 0., 0., 2, map_x=0., map_y=0.)
    grid = passage(lambda y: 0 if 1. <= y < 1.75 else cost)
    assert passage_guides(grid, point) is None
    assert passage_guides(replace(grid, data=b''), point) is None


@pytest.mark.parametrize("robot_x", [-10., -5.9])
def test_request_preserves_successor_and_limits_guide_to_fresh_map(robot_x):
    from types import SimpleNamespace
    from salus_navigation.route_executor_node import RouteExecutorNode
    from salus_interfaces.srv import SetNavGoalLL

    point = RouteWaypoint(0., 0., 0., 2, map_x=0., map_y=0.)
    goal = replace(point, input_index=3, map_x=20., lon=.00018)
    request = SetNavGoalLL.Request(lats=[0.], lons=[goal.lon], map_xs=[20.],
                                   map_ys=[0.], yaws_deg=[3.])
    grid = passage(lambda y: 254 if -.5 <= y < .5 or y >= 2.5 else 0)
    node = SimpleNamespace(
        _guide_map=(grid, 8.), _chunk=SimpleNamespace(waypoints=(goal,)),
        _pose_sample_is_fresh=lambda: True, _pose_sample=SimpleNamespace(x=robot_x, y=0.),
        _nav_goal_horizon_m=120., _steady_now=lambda: 10.,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)),
        _event=lambda *a, **k: None)
    RouteExecutorNode._add_passage_guide(node, point, request)
    assert list(request.map_xs) == [20.]
    node._guide_map = (grid, 10.)
    RouteExecutorNode._add_passage_guide(node, point, request)
    assert request.optional_prefix and list(request.map_xs) == [-4., 4., 20.]
    assert list(request.yaws_deg) == [0., 0., 3.]
    assert request.lat > 0 and request.lon == pytest.approx(-.000036)
    assert node._chunk.waypoints == (goal,)


@pytest.mark.parametrize("lap,retry,expected", [(1, True, True), (2, True, False), (1, False, False)])
def test_guided_transit_retry_only_refreshes_same_successor(lap, retry, expected):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from salus_navigation.blocked_waypoint import TransitVisit
    from salus_navigation.route_executor_node import RouteExecutorNode
    from salus_navigation.route_model import RouteChunk

    point = RouteWaypoint(0., 0., 0., 2, map_x=0., map_y=0.)
    goal = replace(point, input_index=3, map_x=20.)
    visit = TransitVisit(("m", 1, 2), point, ("m", 1, 3),
                         "WAYPOINT_INSUFFICIENT_CLEARANCE", 1., .5, guided=True)
    node = SimpleNamespace(
        _mission=SimpleNamespace(mission_id="m", loop_iteration=lap, chunk_id=1),
        _chunk=RouteChunk((goal,), 3, 3, lap), _transit_visit=visit,
        _set_goal=Mock(), _prepare_checkpoint_tracker=Mock(), _pose=None, _event=Mock(),
        _goal_epoch=1, _last_dispatch_start=None, _steady_now=lambda: 2.,
        _retry_goal_timeout_s=5., _add_passage_guide=Mock(), get_clock=Mock(),
        _guide_map=Mock())
    req = SimpleNamespace(yaws_deg=[0.])
    RouteExecutorNode._send_confirmed_chunk(node, req, require_validated_path=retry)
    assert node._add_passage_guide.called is expected

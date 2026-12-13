from math import nan

from mission import polo_request
from salus_navigation.route_chunker import build_chunk, limit_chunk_to_horizon, next_start
from salus_navigation.route_model import RouteWaypoint
from salus_navigation.route_preparation import prepare


def test_polo_long_leg_keeps_original_checkpoint_after_horizon_cut():
    request = polo_request([{"x": 1.0, "y": 1.0}, {"x": 1.001, "y": 1.0}])
    points = [
        RouteWaypoint(0, 0, nan, index, map_x=x, map_y=0.0)
        for index, x in [(32, 0.0), (33, 125.28)]
    ]
    route = prepare(
        points, loop=request.loop, input_count=2, spacing_m=request.leg_spacing_m,
        chunk_span_m=request.chunk_span_m, chunk_max_waypoints=request.chunk_max_waypoints,
        curve_tangent=True,
    )
    chunk = build_chunk(route, 1, mode="adaptive_dense")
    cut = limit_chunk_to_horizon(route, chunk, robot_xy=(1.55, 0), max_goal_distance_m=120)
    assert [round(p.map_x) for p in cut.waypoints] == [35, 70, 105]
    assert not cut.checkpoint_offsets
    following = route.waypoints[next_start(route, cut)]
    assert following.key and following.input_index == 33

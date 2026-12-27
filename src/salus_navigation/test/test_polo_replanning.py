from threading import Lock
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped
from salus_interfaces.msg import CmdVelFinal
from salus_interfaces.srv import CheckRouteGuides
from salus_navigation.nav_command_server import CommandArbiter, polo_motion_limit
from salus_navigation.route_executor_node import RouteExecutorNode
from salus_navigation.route_model import RouteWaypoint
from test_restart_clearance import grid


def test_motion_limit_never_boosts_or_starts_below_breakaway():
    def limit(v, measured, reason="path_healthy"):
        command = CommandArbiter.command(v, v / 4., 0, CmdVelFinal.SOURCE_AUTO)
        return polo_motion_limit(command, speed=measured, reason=reason)[0]

    assert limit(.7, 0.).brake_pct == 100
    assert limit(1.19, .01).brake_pct == 100
    assert limit(1.2, 0.).twist.linear.x == 1.2
    assert limit(1.6, None).brake_pct == 100
    assert limit(1.6, 0., "far_obstacle_observed").brake_pct == 100
    assert limit(.4, .6, "path_collision").twist.linear.x == .4
    slowed = limit(1.6, 1.5, "far_obstacle_persistent")
    assert slowed.twist.linear.x == .65
    assert slowed.twist.angular.z == .65 / 4.


def test_replan_matches_pruned_suffix_and_keeps_real_checkpoint():
    points = tuple(RouteWaypoint(0., 0., 0., i, key=i == 2, map_x=x, map_y=0.)
                   for i, x in enumerate((-20., 0., 25.)))
    node = SimpleNamespace(
        _lock=Lock(), _chunk=SimpleNamespace(waypoints=points), _collision_stop=False,
        _guide_map=(grid((.4, .1, 254)), 4.), _steady_now=lambda: 4.2,
        _pose_sample_is_fresh=lambda: True,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10200000000)),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )

    def skip(*xs):
        req = CheckRouteGuides.Request()
        for x in xs:
            p = PoseStamped()
            p.header.frame_id = "map"
            p.pose.position.x = x
            req.goals.append(p)
        return RouteExecutorNode._check_remaining_guides(
            node, req, CheckRouteGuides.Response()).skip_count

    assert skip(0., 25.) == 1
    assert skip(0., 24.) == 0
    assert skip(25.) == 0
    assert skip(-20., 0., 25.) == 0
    node._collision_stop = True
    assert skip(0., 25.) == 0
    node._collision_stop = False
    node._steady_now = lambda: 5.1
    assert skip(0., 25.) == 0
    assert node._chunk.waypoints == points


def test_recovery_checks_current_approach_without_skipping_or_spending_abort_evidence(monkeypatch):
    from unittest.mock import Mock
    from salus_navigation.blocked_waypoint import WaypointOccupancy
    from salus_navigation.route_model import RoutePhase

    points = tuple(RouteWaypoint(0., 0., 0., i, map_x=x, map_y=0.)
                   for i, x in enumerate((0., 12.)))
    req = CheckRouteGuides.Request()
    for point in points:
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x = point.map_x
        req.goals.append(goal)
    key = ("patrol", 1, 0)
    node = SimpleNamespace(
        _lock=Lock(), _chunk=SimpleNamespace(waypoints=points), _collision_stop=False,
        _pending_waypoint_for_occupancy=lambda **kw: (key, points[0]),
        _mission=SimpleNamespace(phase=RoutePhase.ACTIVE, parent_patrol_id="patrol"),
        _pose_sample_is_fresh=lambda: True, _pose_sample=SimpleNamespace(x=-10., y=0.),
        _pose_stopped=True, _nav_failure_code="", _early_occupied_bypass=True,
        _waypoint_occupancy=WaypointOccupancy(), _approach_occupancy=WaypointOccupancy(),
        _arrival_dispatch_ns=9_000_000_000, _waypoint_bypass=None, _transit_visit=None,
        _reported_occupied_waypoint=None, _observe_lookahead_checkpoint=Mock(),
        _goal_request_pending=False, _retry_data_block=lambda now: "", get_clock=Mock(),
        _candidate_rejection="", _candidate_retry_at_ns=None, _action=None)
    monkeypatch.setattr("salus_navigation.route_executor_node.costmap_view_from_message", lambda m: m.view)

    def observe(t, cost=254):
        node._steady_now = lambda: t
        node.get_clock.return_value.now.return_value.nanoseconds = int(t * 1e9)
        msg = SimpleNamespace(header=SimpleNamespace(frame_id="map"),
                              view=grid((-1.25, .1, cost), (-1.15, .1, cost), stamp=t))
        RouteExecutorNode._on_waypoint_costmap(node, msg)

    def blocked():
        answer = RouteExecutorNode._check_remaining_guides(node, req, CheckRouteGuides.Response())
        assert answer.skip_count == 0
        return answer.approach_blocked

    observe(10.)
    assert not blocked()
    observe(11.1)
    assert blocked()
    for name, value in [("_pose_stopped", False), ("_collision_stop", True),
                        ("_arrival_dispatch_ns", 11_000_000_000), ("_steady_now", lambda: 12.2),
                        ("_retry_data_block", lambda now: "TF_STALE"),
                        ("_candidate_rejection", "candidate_invalid:clearance_degraded"),
                        ("_candidate_retry_at_ns", 9_000_000_000),
                        ("_pose_sample_is_fresh", lambda: False), ("_early_occupied_bypass", False)]:
        with monkeypatch.context() as patch:
            patch.setattr(node, name, value)
            assert not blocked(), name
    req.goals[1].pose.position.x += 1.
    assert not blocked()
    req.goals[1].pose.position.x -= 1.
    observe(11.4, 0)
    assert not blocked()

    observe(11.6)
    observe(12.7)
    assert blocked()
    RouteExecutorNode._apply_terminal_result(node, "aborted", "NO_VALID_PATH")
    dispatch = (key, node._arrival_dispatch_ns)
    observe(12.9)
    assert not node._approach_occupancy.ready_for_preview(dispatch, now=12.9)
    observe(14.)
    assert node._approach_occupancy.ready_for_preview(dispatch, now=14.)
    assert not blocked()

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

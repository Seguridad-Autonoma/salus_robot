"""Exercise actual service adapter decisions without a ROS executor or hardware."""

from types import SimpleNamespace as NS

from salus_interfaces.msg import PathHealth
from salus_interfaces.srv import EvaluatePathHealth
from salus_navigation.maneuver_guard import ManeuverConfig, ManeuverWait
from salus_navigation.path_health import CostmapView, PathHealthNode, PathHealthPolicy
from test_path_health import make_path
from test_maneuver_guard import arc


def node_fixture(monkeypatch):
    node = object.__new__(PathHealthNode)
    node._awaiting_initial_path = False
    node._last_evidence = {}
    node._restart_evidence_enabled = False
    node._restart_after_ns = 0
    node._evidence_pub = NS(publish=lambda _message: None)
    node._policy = PathHealthPolicy()
    node._maneuver_config = ManeuverConfig(wait_s=5)
    node._maneuver_wait = ManeuverWait(node._maneuver_config)
    node._maneuver_key = None
    node._maneuver_progress_m = 0.0
    node._costmap_frame = 'map'
    node._costmap = CostmapView(10., 20, 20, -100., -100., 10., (0,) * 400)
    node._keepout_revision = None
    stamp = PathHealth().stamp
    stamp.sec = 10
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000, to_msg=lambda: stamp))
    node.get_parameter = lambda name: NS(value='base_footprint' if name == 'base_frame' else 1.5)
    node._tf_buffer = NS(lookup_transform_core=lambda *_args: NS(
        header=NS(stamp=NS(sec=10, nanosec=0)),
        transform=NS(translation=NS(x=0., y=0.), rotation=NS(x=0., y=0., z=0., w=1.))))
    published = []
    node._pub = NS(publish=published.append)
    clock = [0.]
    monkeypatch.setattr('salus_navigation.path_health.time.monotonic', lambda: clock[0])
    return node, published, clock


def evaluate(node, points, context=0):
    request = EvaluatePathHealth.Request()
    request.path = make_path(points)
    request.context = context
    return node._on_evaluate(request, EvaluatePathHealth.Response()).health


def test_candidate_veto_holds_old_path_until_accepted_path_becomes_active(monkeypatch):
    node, published, clock = node_fixture(monkeypatch)
    old = ((0., 0.), (15., 0.))
    assert evaluate(node, old).state == PathHealth.KEEP_PATH
    assert evaluate(node, arc(180), 1).state == PathHealth.STOP_AND_WAIT
    assert published[-1].reason == 'maneuver:WAITING_REPLAN:PLANNER_U_TURN'
    clock[0] = 1
    good = ((0., 0.), (12., 1.))
    assert evaluate(node, good, 1).state == PathHealth.KEEP_PATH
    assert published[-1].state == PathHealth.STOP_AND_WAIT
    assert evaluate(node, old).state == PathHealth.STOP_AND_WAIT
    assert evaluate(node, good).state == PathHealth.KEEP_PATH
    assert published[-1].reason == 'path_healthy'


def test_timer_expires_without_requests_and_latches_until_explicit_reset(monkeypatch):
    node, published, clock = node_fixture(monkeypatch)
    evaluate(node, arc(360), 1)
    clock[0] = 5
    node._tick_maneuver_wait()
    assert published[-1].reason == 'maneuver:NEEDS_OPERATOR:PLANNER_LOOP'
    assert evaluate(node, ((0., 0.), (15., 0.)), 1).state == PathHealth.STOP_AND_WAIT
    request = EvaluatePathHealth.Request(context=EvaluatePathHealth.Request.RESET)
    node._on_evaluate(request, EvaluatePathHealth.Response())
    assert published[-1].state == PathHealth.STOP_AND_WAIT
    assert evaluate(node, ((0., 0.), (15., 0.)), 1).state == PathHealth.KEEP_PATH


def test_stale_data_during_wait_cannot_clear_or_renew_deadline(monkeypatch):
    node, published, clock = node_fixture(monkeypatch)
    evaluate(node, arc(180), 1)
    node._costmap = None
    clock[0] = 4
    assert evaluate(node, ((0., 0.), (15., 0.)), 1).state == PathHealth.STOP_AND_WAIT
    assert published[-1].wait_remaining_s == 1
    clock[0] = 5
    node._tick_maneuver_wait()
    assert 'NEEDS_OPERATOR' in published[-1].reason


def test_active_path_becoming_inadmissible_stops_without_waiting_for_a_replan(monkeypatch):
    node, published, clock = node_fixture(monkeypatch)
    result = evaluate(node, arc(180))
    assert result.state == PathHealth.STOP_AND_WAIT
    assert published[-1].reason == 'maneuver:WAITING_REPLAN:PLANNER_U_TURN'


def test_restart_evidence_reports_candidate_clearance_without_changing_admission(monkeypatch):
    node, _, _ = node_fixture(monkeypatch)
    evidence = []
    node._restart_evidence_enabled = True
    node._restart_local_grid = ("odom", node._costmap)
    node._evidence_pub = NS(publish=evidence.append)
    result = evaluate(node, ((0., 0.), (15., 0.)), EvaluatePathHealth.Request.CANDIDATE)
    assert result.state == PathHealth.KEEP_PATH
    values = {item.key: item.value for item in evidence[-1].status[0].values}
    assert values["restart_candidate_curvature"] == "0.0"
    assert values["restart_global_arc_clear"] == "True"
    assert values["restart_local_arc_clear"] == "True"


def test_restart_validation_requires_new_candidate_and_both_post_collision_maps(monkeypatch):
    from salus_interfaces.srv import ValidateCollisionRestart

    node, _, _ = node_fixture(monkeypatch)
    node._restart_evidence_enabled = True
    node._restart_local_grid = ("odom", node._costmap)
    request = EvaluatePathHealth.Request(
        path=make_path(((0., 0.), (15., 0.))), context=EvaluatePathHealth.Request.CANDIDATE)
    request.path.header.stamp.sec = 10
    node._on_evaluate(request, EvaluatePathHealth.Response())
    validation = ValidateCollisionRestart.Request(
        path_header=request.path.header, pose_count=2, curvature=0.)
    validation.blocked_at.sec = 9
    assert node._on_validate_collision_restart(validation, ValidateCollisionRestart.Response()).clear
    validation.blocked_at.sec = 10
    assert not node._on_validate_collision_restart(validation, ValidateCollisionRestart.Response()).clear
    validation.blocked_at.sec = 9
    node._restart_local_grid = ("odom", CostmapView(10., 20, 20, -100., -100., 9., (0,) * 400))
    assert not node._on_validate_collision_restart(validation, ValidateCollisionRestart.Response()).clear


def test_restart_validation_rejects_occupied_destination_beyond_initial_arc(monkeypatch):
    from salus_interfaces.srv import ValidateCollisionRestart

    node, _, _ = node_fixture(monkeypatch)
    node._restart_evidence_enabled = True
    node._restart_local_grid = ("odom", node._costmap)
    path = make_path(((0., 0.), (30., 0.)))
    path.header.stamp.sec = 10
    node._restart_candidate = (path, ((30., 0.),))
    data = [0] * 400
    data[10 * 20 + 13] = 254
    node._costmap = CostmapView(10., 20, 20, -100., -100., 10., data)
    request = ValidateCollisionRestart.Request(path_header=path.header, pose_count=2)
    request.blocked_at.sec = 9
    assert not node._on_validate_collision_restart(request, ValidateCollisionRestart.Response()).clear


def test_empty_active_path_can_request_a_plan_without_releasing_initial_stop(monkeypatch):
    node, published, _ = node_fixture(monkeypatch)
    evaluate(node, (), EvaluatePathHealth.Request.RESET)
    assert evaluate(node, ()).state == PathHealth.REPLAN
    assert published[-1].state == PathHealth.STOP_AND_WAIT
    candidate = ((0., 0.), (15., 0.))
    assert evaluate(node, candidate, EvaluatePathHealth.Request.CANDIDATE).state == PathHealth.KEEP_PATH
    assert published[-1].state == PathHealth.KEEP_PATH


def test_input_freshness_expires_without_any_path_evaluation(monkeypatch):
    node, published, clock = node_fixture(monkeypatch)
    inputs = []
    node._inputs_pub = NS(publish=inputs.append)
    node._costmap_received_at = 0.0
    node._publish_inputs()
    clock[0] = 2.0
    node._publish_inputs()
    assert [item.reason for item in inputs] == ["inputs_fresh", "costmap_stale"]
    assert not published


def test_preview_rejects_maneuver_without_publishing_or_latching(monkeypatch):
    node, published, _ = node_fixture(monkeypatch)
    active = ((0., 0.), (15., 0.))
    assert evaluate(node, active).state == PathHealth.KEEP_PATH
    count = len(published)
    request = EvaluatePathHealth.Request(
        path=make_path(arc(180)), context=EvaluatePathHealth.Request.RESET)
    preview = node._on_preview(request, EvaluatePathHealth.Response()).health
    assert preview.state == PathHealth.STOP_AND_WAIT
    assert "PLANNER_U_TURN" in preview.reason
    assert len(published) == count
    assert evaluate(node, active).state == PathHealth.KEEP_PATH

from salus_navigation.route_executor_node import terminal_nav_result_is_current


def test_old_cancel_is_ignored_while_new_goal_request_is_pending() -> None:
    assert not terminal_nav_result_is_current(
        request_pending=True,
        goal_active=False,
        result_text="cancelled",
        result_event_id=14,
        request_event_floor=10,
        last_result_event_id=10,
    )


def test_old_cancel_is_ignored_after_new_request_boundary_is_known() -> None:
    assert not terminal_nav_result_is_current(
        request_pending=False,
        goal_active=False,
        result_text="cancelled",
        result_event_id=14,
        request_event_floor=15,
        last_result_event_id=10,
    )


def test_new_terminal_result_after_request_boundary_is_consumed() -> None:
    assert terminal_nav_result_is_current(
        request_pending=False,
        goal_active=False,
        result_text="succeeded",
        result_event_id=17,
        request_event_floor=15,
        last_result_event_id=14,
    )


def test_duplicate_terminal_result_is_not_consumed_twice() -> None:
    assert not terminal_nav_result_is_current(
        request_pending=False,
        goal_active=False,
        result_text="succeeded",
        result_event_id=17,
        request_event_floor=15,
        last_result_event_id=17,
    )


def test_shared_waypoint_arrival_rejects_stale_or_unrelated_evidence():
    from contextlib import nullcontext
    from types import SimpleNamespace

    from salus_interfaces.msg import WaypointArrival
    from salus_navigation.route_executor_node import RouteExecutorNode

    route = SimpleNamespace(
        _arrival_dispatch_ns=1_000_000_000,
        _arrival_plan_ns=None,
        _arrival_measurement=None,
        _lock=nullcontext(),
        _collision_stop=False,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2_100_000_000)),
        _chunk=SimpleNamespace(waypoints=[SimpleNamespace(map_x=10., map_y=0., input_index=0)]),
        _mission=SimpleNamespace(mission_id="test", chunk_id=1),
        _event=lambda *args, **kwargs: None,
    )

    def record(kind, plan, stamp=2, goal=10., robot=8.):
        message = WaypointArrival(kind=kind)
        message.header.frame_id = "map"
        message.header.stamp.sec = stamp
        message.plan_stamp.sec, message.plan_stamp.nanosec = divmod(plan, 1_000_000_000)
        message.waypoint.x = goal
        message.position.x = robot
        RouteExecutorNode._on_arrival_evidence(route, message)

    adopted = WaypointArrival.PLAN_ADOPTED
    confirmed = WaypointArrival.ARRIVAL_CONFIRMED
    record(adopted, 900_000_000)
    assert route._arrival_plan_ns is None
    plan = 1_100_000_000
    record(adopted, plan)
    record(confirmed, 1_200_000_000)
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    for parameters in ({"stamp": 1}, {"goal": 11.}, {"robot": 7.49}, {"robot": float("nan")}):
        record(confirmed, plan, **parameters)
        assert RouteExecutorNode._shared_arrival_pose(route) is None

    record(confirmed, plan)
    record(adopted, 1_200_000_000)
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    record(adopted, plan)
    assert route._arrival_plan_ns == 1_200_000_000

    record(confirmed, route._arrival_plan_ns)
    route._collision_stop = True
    assert RouteExecutorNode._shared_arrival_pose(route) is None
    route._collision_stop = False
    record(confirmed, route._arrival_plan_ns)
    assert RouteExecutorNode._shared_arrival_pose(route) == (8., 0.)
    assert RouteExecutorNode._shared_arrival_pose(route) is None


def test_retry_requires_health_for_a_newly_adopted_plan():
    from types import SimpleNamespace

    from salus_interfaces.msg import PathHealth
    from salus_navigation.route_executor_node import RouteExecutorNode

    health = PathHealth(state=PathHealth.KEEP_PATH, reason="path_healthy", checked_samples=73)
    health.stamp.sec = 115
    route = SimpleNamespace(
        _path_health=health, _path_inputs_reason=lambda now: "inputs_fresh",
        _require_retry_adoption=True, _candidate_retry_at_ns=96_000_000_000,
        _arrival_dispatch_ns=97_000_000_000, _arrival_plan_ns=None,
    )
    validate = RouteExecutorNode._retry_path_validated
    # Clearing the map can make an older plan look healthy again.
    for stamp in (None, 7, 96, 97, 116):
        route._arrival_plan_ns = None if stamp is None else stamp * 10**9
        assert not validate(route, 115.)
    route._arrival_plan_ns = 115_000_000_000
    assert validate(route, 115.)
    health.checked_samples = 0
    assert not validate(route, 115.)
    health.checked_samples = 73
    route._path_inputs_reason = lambda now: "COSTMAP_STALE"
    assert not validate(route, 115.)


def test_retry_without_observed_controller_keeps_existing_simulation_contract():
    from types import SimpleNamespace

    from salus_interfaces.msg import PathHealth
    from salus_navigation.route_executor_node import RouteExecutorNode

    health = PathHealth(state=PathHealth.KEEP_PATH, checked_samples=1)
    health.stamp.sec = 2
    route = SimpleNamespace(
        _path_health=health, _path_inputs_reason=lambda now: "inputs_fresh",
        _require_retry_adoption=False, _candidate_retry_at_ns=1_000_000_000,
        _arrival_plan_ns=None,
    )
    assert RouteExecutorNode._retry_path_validated(route, 2.)
    health.stamp.sec = 1
    assert not RouteExecutorNode._retry_path_validated(route, 2.)

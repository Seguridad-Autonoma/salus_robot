"""Limits of the offline arrival experiment."""
from types import SimpleNamespace

from transit_arrival import choose


def test_exclusions_and_original_priority():
    p = dict(map_x=5., map_y=0., role='normal', action_json='', yaw_explicit=False)
    ctx = dict(transit=True, start=(0., 0., 0.), next_xy=(10., 0.), obstacle=(5., -1.),
               tolerance=1.2, rejection='candidate_invalid:clearance_degraded')

    def forbidden(*args):
        raise AssertionError('unexpected fallback')

    def select(point, original=None, **override):
        return choose(SimpleNamespace(**point), original=original, plan=forbidden,
                      validate=forbidden, **{**ctx, **override})

    original = [(5., 0., 0.)]
    assert select(p, original) is original
    for change in (dict(role='home'), dict(role='inspection'), dict(action_json='inspect'),
                   dict(yaw_explicit=True)):
        assert select({**p, **change}) is None
    for change in (dict(transit=False), dict(next_xy=None), dict(next_xy=(1., 0.)),
                   dict(obstacle=None), dict(rejection='maneuver:NEEDS_OPERATOR:PLANNER_U_TURN')):
        assert select(p, **change) is None


def test_outside_endpoint_and_failed_validation_do_not_credit():
    point = SimpleNamespace(map_x=5., map_y=0., role='normal', action_json='', yaw_explicit=False)
    attempts = []

    def plan(target):
        attempts.append(target)
        return [(7., 0., 0.)] if len(attempts) == 1 else [target]

    assert choose(point, original=None, plan=plan, validate=lambda path: False, tolerance=1.2,
                  transit=True, start=(0., 0., 0.), next_xy=(10., 0.), obstacle=(5., -1.),
                  rejection='candidate_invalid:clearance_degraded') is None
    assert len(attempts) == 2

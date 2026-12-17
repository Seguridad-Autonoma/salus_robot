import math

import pytest

from salus_control.steering_curvature import adjustment, estimate, PlanFilter


def test_curve_profiles():
    assert adjustment(estimate([(0, 0), (6, 0)])) == 128
    assert adjustment(0.05) == 169
    assert adjustment(0.13) == 219
    for sign in (-1, 1):
        points = [(10 * math.cos(i / 100), sign * 10 * math.sin(i / 100)) for i in range(60)]
        assert estimate(points) == pytest.approx(0.1, abs=0.001)
    assert estimate([(0, 0), (0, 0), (2, 1)]) is None
    assert estimate([(0, 0), (math.nan, 1)]) is None
    codes = [adjustment(i / 1000) for i in range(301)]
    assert codes == sorted(codes)


def test_fresh_plan_only():
    plan = PlanFilter()
    points = [(0, 0), (5, 0)]
    plan.update(points, 1, 1, 0.02, "base_footprint")
    assert plan.code(1.1) == 128
    with pytest.raises(RuntimeError):
        plan.code(1.2)
    for frame, stamp, age in [("map", 2, 0), ("base_footprint", 1, 0),
                              ("base_footprint", 3, 0.5)]:
        plan.update(points, 2, stamp, age, frame)
        with pytest.raises(RuntimeError):
            plan.code(2)


@pytest.mark.parametrize("ms", [150, 250, 350, 400])
def test_cache_never_extends_original_deadline(ms):
    plan = PlanFilter(ms)
    frame = "base_footprint"
    points = [(0, 0), (6, 0)]
    plan.update(points, 1, 5, .04, frame)
    for stamp, age in [(5, 0), (4, .01), (6, .6), (7, -.01)]:
        plan.update(points, 1.08, stamp, age, frame)
        assert plan.code(1.08) == 128
    with pytest.raises(RuntimeError):
        plan.code(1 + ms / 1000 - .039)
    plan.update(points, 2, 8, .01, frame)
    plan.update([], 2.01, 9, .01, frame)
    with pytest.raises(RuntimeError):
        plan.code(2.02)


def test_window_limit():
    with pytest.raises(ValueError):
        PlanFilter(401)


def test_recovery_needs_two_distinct_new_plans():
    from salus_control.steering_curvature import TrialPlan
    trial = TrialPlan()
    points = [(0, 0), (5, 0)]
    with pytest.raises(RuntimeError):
        trial.code(0)
    trial.update(points, 1, 1, 0, "base_footprint")
    assert trial.code(1.01) == 128
    assert trial.code(1.41) == 255
    trial.update(points, 1.42, 2, .05, "base_footprint")
    trial.update(points, 1.5, 3, 0, "base_footprint")
    trial.update(points, 1.6, 3, 0, "base_footprint")
    assert trial.code(1.7) == 255
    trial.update(points, 1.8, 4, 0, "base_footprint")
    assert trial.code(1.9) == 128
    assert trial.recoveries == 1

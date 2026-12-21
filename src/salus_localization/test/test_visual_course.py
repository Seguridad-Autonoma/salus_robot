import pytest

from salus_localization.visual_course import VisualCourse


@pytest.mark.parametrize('bad', [
    dict(reverse=True), dict(speed=0.), dict(speed=-1.), dict(steer=9.),
    dict(yaw_rate=.20), dict(age=.6), dict(manual=False), dict(speed=3.),
    dict(longitude=20.), dict(latitude=float('nan')), dict(stamp=8.),
    dict(latitude=.4/111320), dict(stamp=2.5),
])
def test_manual_visual_course_requires_continuous_evidence(bad):
    course = VisualCourse()

    def sample(i, override):
        fields = dict(stamp=1+i*.5, latitude=0., longitude=i*.51/111320,
                      speed=1.02, steer=0., yaw_rate=0., manual=True,
                      source='PI', reverse=False, age=.1)
        course.motion(1+i*.5, 1.02, 0., 0.)
        course.observe(**{**fields, **override})

    for i in range(5):
        sample(i, {})
    assert course.degrees == pytest.approx(0.)
    sample(5, bad)
    assert course.degrees is None
    for i in range(6, 12):
        sample(i, {})
    assert course.degrees == pytest.approx(0.)


def test_slow_float_and_bounded_inertial_prediction():
    course = VisualCourse()
    for i in range(46):
        t = 1+i*.1
        course.motion(t, .5, 0., 0.)
        if i % 5 == 0:
            course.observe(t, 0., i*.05/111320, speed=.5, steer=0., yaw_rate=0.,
                           manual=True, source='PI', reverse=False, age=0.)
    assert course.degrees == pytest.approx(0.)
    for i in range(1, 11):
        course.motion(t+i*.1, .5, .04, .04)
    assert 2 < course.degrees < 2.4
    for i in range(11, 22):
        course.motion(t+i*.1, .5, .04, .04)
    assert course.degrees is None


def straight_sample(course, i, *, east_sign=1., latitude=0., speed=1.1, steer=0., gyro=0.):
    t = 1+i*.5
    course.motion(t, speed, gyro, gyro)
    course.observe(t, latitude, east_sign*i*.55/111320, speed=speed, steer=steer,
                   yaw_rate=gyro, manual=True, source='PI', reverse=False, age=.1)


@pytest.mark.parametrize('motion', [
    (3.6, 1., 0., 0.), (3., 1., 0., 0.), (3.1, -1., 0., 0.),
    (3.1, 1., .19, .19), (3.1, 1., .03, -.11), (3.1, 1., float('nan'), 0.),
])
def test_prediction_drops_on_missing_or_inconsistent_motion(motion):
    course = VisualCourse()
    for i in range(5):
        straight_sample(course, i)
    assert course.degrees == pytest.approx(0.)
    course.motion(*motion)
    assert course.degrees is None
    assert not course.samples


def test_correction_wraps_at_west_and_never_refreshes_from_steering():
    course = VisualCourse()
    for i in range(5):
        straight_sample(course, i, east_sign=-1., latitude=i*.01/111320)
    assert course.degrees > 178.
    straight_sample(course, 5, east_sign=-1., latitude=-.01/111320)
    assert abs(course.degrees) > 178.
    anchor = course.anchor
    straight_sample(course, 6, east_sign=-1., steer=5., gyro=.06)
    assert course.anchor == anchor
    assert course.degrees is not None


def test_jitter_is_bounded_and_stationary_drift_cannot_anchor():
    course = VisualCourse()
    for i in range(10):
        straight_sample(course, i, speed=0.)
        assert course.degrees is None
    for i in range(21):
        t = 10+i*.2
        course.motion(t, 1., 0., 0.)
        if i % 2 == 0:
            course.observe(t, (-1)**(i//2)*.02/111320, i*.2/111320, speed=1., steer=0.,
                           yaw_rate=0., manual=True, source='PI', reverse=False, age=0.)
    assert abs(course.degrees) < 1.

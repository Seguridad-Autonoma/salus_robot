import pytest

from salus_localization.visual_course import VisualCourse


@pytest.mark.parametrize('bad', [
    dict(reverse=True), dict(speed=0.), dict(speed=-1.), dict(steer=5.),
    dict(yaw_rate=.12), dict(age=.6), dict(manual=False), dict(speed=3.),
    dict(longitude=20.), dict(latitude=float('nan')), dict(stamp=8.),
    dict(latitude=.4/111320), dict(stamp=2.5),
])
def test_manual_visual_course_requires_continuous_evidence(bad):
    course = VisualCourse()

    def sample(i, override):
        fields = dict(stamp=1+i*.5, latitude=0., longitude=i*.51/111320,
                      speed=1.02, steer=0., yaw_rate=0., manual=True,
                      source='PI', reverse=False, age=.1)
        course.observe(**{**fields, **override})

    for i in range(5):
        sample(i, {})
    assert course.degrees == pytest.approx(0.)
    sample(5, bad)
    assert course.degrees is None
    for i in range(6, 12):
        sample(i, {})
    assert course.degrees == pytest.approx(0.)

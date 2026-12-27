import math
from salus_perception.scan_filters import clean_ranges, is_ground_point, obstacle_points

def test_ground_filter_keeps_curb_and_removes_flat_ground() -> None:
    points=[(1.0,0.0,0.0),(1.0,0.0,0.15),(1.0,0.0,0.35)]
    assert is_ground_point(*points[0]) and is_ground_point(*points[1])
    assert obstacle_points(points)==[points[2]]


def test_ground_filter_rejects_invalid_and_distant_points() -> None:
    assert not is_ground_point(float("nan"), 0.0, 0.0)
    assert not is_ground_point(25.0, 0.0, 0.0)

def test_scan_noise_filter_rejects_invalid_and_isolated_speckles() -> None:
    cleaned=clean_ranges([math.nan,0.1,2.0,10.0,10.1,10.0,30.0])
    assert math.isinf(cleaned[0]) and math.isinf(cleaned[1]) and math.isinf(cleaned[2])
    assert cleaned[3:6]==[10.0,10.1,10.0] and math.isinf(cleaned[6])


def test_speckle_filter_matches_independent_reference() -> None:
    import random

    rng = random.Random(429)
    for size in (0, 1, 2, 5, 360):
        for window in (0, 1, 2, 5):
            samples = [rng.choice([math.nan, math.inf, -math.inf, 0.399, 0.4,
                                   1.0, 1.29, 1.31, 11.99, 12., 12.01, 20., 20.1])
                       for _ in range(size)]
            expected = []
            for i, value in enumerate(samples):
                valid = 0.4 <= value <= 20.
                supported = any(
                    0 < abs(i - j) <= window and 0.4 <= other <= 20.
                    and abs(other - value) <= 0.30
                    for j, other in enumerate(samples)
                )
                expected.append(value if valid and (value > 12. or supported) else math.inf)
            assert clean_ranges(iter(samples), speckle_window=window) == expected


def test_far_return_can_support_near_return_without_wrapping_edges() -> None:
    ranges = [2., math.inf, math.inf, 12., 12.1, math.inf, 2.]
    assert clean_ranges(ranges) == [math.inf, math.inf, math.inf, 12., 12.1, math.inf, math.inf]

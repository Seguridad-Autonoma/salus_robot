"""Experimental, offline-only recovery transform for quantitative comparison.

The added outer product bounds the squared displacement between the actual
measurement and the synthetic one; it is a modelling assumption, not a
calibrated GNSS covariance. It is intentionally not wired into the ROS guard.
"""
import math


def limit_with_uncertainty(measurement, prediction, covariance, dt, *, rate_mps=.4):
    """Return synthetic XY and a 2x2 covariance, or reject invalid input."""
    values = (*measurement, *prediction, *covariance, dt, rate_mps)
    if not all(math.isfinite(v) for v in values) or not 0 < dt <= 1 or rate_mps <= 0:
        raise ValueError('invalid recovery sample')
    xx, xy, yx, yy = covariance
    if xx <= 0 or yy <= 0 or abs(xy-yx) > 1e-9 or xx*yy < xy*xy:
        raise ValueError('invalid covariance')
    dx, dy = measurement[0]-prediction[0], measurement[1]-prediction[1]
    distance = math.hypot(dx, dy)
    scale = min(1., rate_mps*dt/distance) if distance else 1.
    limited = (prediction[0]+scale*dx, prediction[1]+scale*dy)
    bias_x, bias_y = measurement[0]-limited[0], measurement[1]-limited[1]
    return limited, (xx+bias_x*bias_x, xy+bias_x*bias_y,
                     yx+bias_y*bias_x, yy+bias_y*bias_y)

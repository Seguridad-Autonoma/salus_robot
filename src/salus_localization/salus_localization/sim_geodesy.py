"""WGS84 horizontal coordinates for Gazebo maps, independent of ROS."""
from math import atan2, cos, degrees, hypot, radians, sin, sqrt

_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)


def _meridian(lat: float) -> tuple[float, float]:
    """Return distance to the polar axis and ECEF Z at zero ellipsoid height."""
    radius = _A / sqrt(1.0 - _E2 * sin(lat)**2)
    return radius * cos(lat), radius * (1.0 - _E2) * sin(lat)


def project_fix(
    latitude: float, longitude: float, datum_lat: float, datum_lon: float,
    datum_yaw_deg: float = 0.0,
) -> tuple[float, float]:
    """Project a point onto the datum tangent plane, then rotate ENU into map."""
    lat0 = radians(datum_lat)
    delta = radians(longitude - datum_lon)
    r0, z0 = _meridian(lat0)
    r, z = _meridian(radians(latitude))
    # ECEF axes rotated so the datum meridian has longitude zero.
    east = r * sin(delta)
    north = cos(lat0) * (z - z0) - sin(lat0) * (r * cos(delta) - r0)
    yaw = radians(datum_yaw_deg)
    return cos(yaw)*east + sin(yaw)*north, -sin(yaw)*east + cos(yaw)*north


def geodetic_offset(
    latitude_deg: float, longitude_deg: float, north_m: float, east_m: float,
) -> tuple[float, float]:
    """Convert a horizontal ENU displacement at zero local Up to latitude/longitude."""
    if north_m == 0.0 and east_m == 0.0:
        return latitude_deg, longitude_deg
    lat0 = radians(latitude_deg)
    r0, z0 = _meridian(lat0)
    x = r0 - north_m * sin(lat0)
    z = z0 + north_m * cos(lat0)
    r = hypot(x, east_m)
    # Convert ECEF back to geodetic latitude using the ellipsoid normal.
    lat = lat0
    for _ in range(5):
        radius = _A / sqrt(1.0 - _E2 * sin(lat)**2)
        lat = atan2(z + _E2 * radius * sin(lat), r)
    return degrees(lat), longitude_deg + degrees(atan2(east_m, x))

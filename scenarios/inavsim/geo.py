"""Earth, attitude and atmosphere helpers, with INAV's own conventions."""
import math

GRAVITY = 9.80665
EARTH_RADIUS_M = 6371000.0
M_PER_DEG_LAT = 2 * math.pi / 360 * EARTH_RADIUS_M


def offset(lat, lon, north_m, east_m):
    """The point north_m and east_m from lat, lon (flat earth: fine over a flying field)."""
    return lat + north_m / M_PER_DEG_LAT, lon + east_m / (M_PER_DEG_LAT * math.cos(math.radians(lat)))


def isa_pressure(alt_m):
    """ISA static pressure [Pa] at an altitude above sea level."""
    return 101325.0 * (1.0 - 2.25577e-5 * alt_m) ** 5.25588


def magnetic_north(lat, lon):
    """The earth field's direction (north, east, up), as INAV's earth frame has it, from a centred dipole: its
    inclination, no declination."""
    pole_lat, pole_lon = math.radians(80.7), math.radians(-72.7)
    lat_r, lon_r = math.radians(lat), math.radians(lon)
    geomag_lat = math.asin(math.sin(lat_r) * math.sin(pole_lat)
                           + math.cos(lat_r) * math.cos(pole_lat) * math.cos(lon_r - pole_lon))
    incl = math.atan(2.0 * math.tan(geomag_lat))
    return math.cos(incl), 0.0, -math.sin(incl)


def quaternion_from_rpy(roll_dd, pitch_dd, yaw_dd):
    """INAV's computeQuaternionFromRPY, angles in decidegrees."""
    roll = roll_dd - 3600 if roll_dd > 1800 else roll_dd
    pitch = pitch_dd - 3600 if pitch_dd > 1800 else pitch_dd
    yaw = yaw_dd - 3600 if yaw_dd > 1800 else yaw_dd
    cr, sr = math.cos(math.radians(roll / 10.0) / 2), math.sin(math.radians(roll / 10.0) / 2)
    cp, sp = math.cos(math.radians(pitch / 10.0) / 2), math.sin(math.radians(pitch / 10.0) / 2)
    cy, sy = math.cos(math.radians(-yaw / 10.0) / 2), math.sin(math.radians(-yaw / 10.0) / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def quaternion_multiply(a, b):
    return (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])


def earth_to_body(v_ned, q):
    """INAV's transformVectorEarthToBody: NED to NEU, then q* v q."""
    vq = (0.0, v_ned[0], -v_ned[1], v_ned[2])
    conj = (q[0], -q[1], -q[2], -q[3])
    r = quaternion_multiply(quaternion_multiply(conj, vq), q)
    return r[1], r[2], r[3]


def gravity_mg(roll_dd, pitch_dd, yaw_dd):
    """What an accelerometer standing still at this attitude reads [mg]."""
    return tuple(earth_to_body((0.0, 0.0, 1000.0), quaternion_from_rpy(roll_dd, pitch_dd, yaw_dd)))

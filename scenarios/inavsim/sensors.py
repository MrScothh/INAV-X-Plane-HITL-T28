"""The simulator's state as INAV's sensors, with error models and faults on top."""
import collections
import math
import random
from dataclasses import dataclass, replace

from . import geo
from . import simframe as sf

GPS_PERIOD_S = 0.1
RANGEFINDER_MAX_M = 10.0
MAG_SCALE = 16000.0          # INAV divides by 20: 800 counts for the full field
STUCK_PITOT_CMS = 1777       # 64 km/h, as the X-Plane plugin's stuck pitot


@dataclass
class Truth:
    """What the simulator knows, in INAV's conventions (body x forward; attitude as INAV's attitude.values)."""
    time: float                  # physics time [s]
    lat: float
    lon: float
    alt_asl: float               # [m]
    agl: float = None            # height over the ground [m], if the simulator gives it
    roll_dd: int = 0
    pitch_dd: int = 0
    yaw_dd: int = 0              # heading, 0-3599
    acc_mg: tuple = (0.0, 0.0, 1000.0)
    gyro_dps: tuple = (0.0, 0.0, 0.0)
    vel_ned: tuple = (0.0, 0.0, 0.0)   # [m/s]
    groundspeed: float = 0.0     # [m/s]
    course_deg: float = 0.0
    airspeed: float = None       # [m/s]
    vbat: float = None           # [V]
    current: float = None        # [A]
    crashed: bool = False

    def still(self):
        """This state with nothing moving: no rotation, gravity alone on the accelerometer."""
        return replace(self, gyro_dps=(0.0, 0.0, 0.0), acc_mg=geo.gravity_mg(self.roll_dd, self.pitch_dd, self.yaw_dd))


# Noise measured on a 1.2 m T-28 (5-60 Hz band of the filtered sensors): at 1000 us and per 100 us of throttle more
GYRO_NOISE = ((0.946, 0.286), (0.318, 0.103), (0.160, 0.076))          # deg/s
ACC_NOISE = ((0.0282, 0.0117), (0.0478, 0.0142), (0.1121, 0.0467))     # m/s2
MAG_NOISE = (8.8, 13.3, 25.3)                                          # INAV counts against a 1051 count field
BARO_NOISE_M = 0.18


class SensorModel:
    """Builds the frame from the simulator's truth (base_frame), then adds the error models and faults (apply).
    apply also works on a frame someone else built, as the X-Plane plugin's."""

    def __init__(self, opts):
        self.o = opts
        self.rng = random.Random(opts.seed)
        self.mag_north = None
        self.last_gps = -1.0
        self.gps_queue = collections.deque()
        self.gps_out = None
        self.frozen = {}
        self.baro_noise = 0.0
        self.baro_noise_t = None

    def base_frame(self, truth, now, gps=True):
        """gps: a new fix may go with it (not while the simulator stalls: the same position, an old velocity)"""
        f = sf.SimFrame()
        # INAV takes the frame's voltage only with SIMULATE_BATTERY: without it a SITL has no battery (no cells)
        f.flags = sf.ENABLE | sf.MUTE_BEEPER | sf.SIMULATE_BATTERY
        if gps and now - self.last_gps >= GPS_PERIOD_S:
            self.last_gps = now
            f.flags |= sf.HAS_NEW_GPS_DATA
        f.lat, f.lon = round(truth.lat * 1e7), round(truth.lon * 1e7)
        f.alt_cm = round(truth.alt_asl * 100)
        f.groundspeed_cms = round(truth.groundspeed * 100)
        f.course_dd = round(truth.course_deg * 10) % 3600
        f.vel_ned_cms = tuple(round(v * 100) for v in truth.vel_ned)
        f.roll_dd, f.pitch_dd, f.yaw_dd = truth.roll_dd, truth.pitch_dd, truth.yaw_dd % 3600
        f.acc_mg = list(truth.acc_mg)
        f.gyro_dps = list(truth.gyro_dps)
        f.pressure_pa = geo.isa_pressure(truth.alt_asl)
        if self.mag_north is None:
            self.mag_north = geo.magnetic_north(truth.lat, truth.lon)
        q = geo.quaternion_from_rpy(f.roll_dd, f.pitch_dd, f.yaw_dd)
        f.mag = [c * MAG_SCALE for c in geo.earth_to_body(self.mag_north, q)]
        if truth.vbat is not None:
            f.vbat_dv = round(truth.vbat * 10)
        if truth.airspeed is not None:
            f.flags |= sf.AIRSPEED
            f.airspeed_cms = round(truth.airspeed * 100)
        if truth.current is not None:
            f.current_da = round(truth.current * 10)
        return f

    def apply(self, f, truth, now, faults, motor_us, armed):
        """Error models and faults on frame f, in place; returns what was done for the log."""
        o = self.o
        info = {}

        # GPS: faults on the fix, then the receiver's latency
        new_gps = bool(f.flags & sf.HAS_NEW_GPS_DATA)
        if "gps_jump" in faults:
            f.lat += round(100.0 / geo.M_PER_DEG_LAT * 1e7)                                # 100 m north at once
        if "gps_drift" in faults:
            f.lat += round((now - faults["gps_drift"]) / geo.M_PER_DEG_LAT * 1e7)          # 1 m/s north, velocity true
        if "gps_altitude" in faults:
            f.alt_cm += 5000                                                             # 50 m up
        gps = (f.gps_fix, f.gps_sats, f.lat, f.lon, f.alt_cm, f.groundspeed_cms, f.course_dd, f.vel_ned_cms)
        if "gps_frozen" in faults:
            gps = self.frozen.setdefault("gps", gps)
        else:
            self.frozen.pop("gps", None)        # a later freeze holds its own moment, not this one's
        if o.gps_delay > 0:
            self.gps_queue.append((now, gps, new_gps))
            new_gps = False
            while self.gps_queue and self.gps_queue[0][0] <= now - o.gps_delay:
                _, self.gps_out, n = self.gps_queue.popleft()
                new_gps = new_gps or n
            gps = self.gps_out or gps
        (f.gps_fix, f.gps_sats, f.lat, f.lon, f.alt_cm, f.groundspeed_cms, f.course_dd, f.vel_ned_cms) = gps
        f.flags &= ~(sf.HAS_NEW_GPS_DATA | sf.GPS_TIMEOUT)
        if "gps_lost" in faults:
            f.flags |= sf.GPS_TIMEOUT
        elif new_gps:
            f.flags |= sf.HAS_NEW_GPS_DATA
        info["new_gps"] = int(bool(f.flags & sf.HAS_NEW_GPS_DATA))

        # gyro and accelerometer noise, growing with the throttle
        if o.sensor_noise and armed:
            g = max(motor_us - 1000.0, 0.0) / 100.0
            for i in range(3):
                f.gyro_dps[i] += self.rng.gauss(0, GYRO_NOISE[i][0] + GYRO_NOISE[i][1] * g)
            for i in range(3):
                f.acc_mg[i] += self.rng.gauss(0, ACC_NOISE[i][0] + ACC_NOISE[i][1] * g) / geo.GRAVITY * 1000
        if o.use_imu:
            f.flags |= sf.USE_IMU

        # barometer: low with the airspeed (static port), in ground effect, with correlated noise
        airspeed = truth.airspeed if truth and truth.airspeed is not None else f.airspeed_cms / 100.0
        agl = truth.agl if truth else None
        low_m = o.baro_error * airspeed ** 2
        if o.baro_ground and agl is not None:
            low_m += o.baro_ground[0] * max(0.0, 1.0 - max(agl, 0.0) / o.baro_ground[1])
        if o.baro_noise:
            dt = 0.0 if self.baro_noise_t is None else min(now - self.baro_noise_t, 1.0)
            self.baro_noise_t = now
            k = math.exp(-dt / o.baro_noise[1])
            self.baro_noise = k * self.baro_noise + math.sqrt(1.0 - k * k) * o.baro_noise[0] * self.rng.gauss(0, 1)
            low_m += self.baro_noise
        if low_m or o.sensor_noise:
            alt_m = truth.alt_asl if truth else f.alt_cm / 100.0
            pa_per_m = geo.isa_pressure(alt_m) - geo.isa_pressure(alt_m + 1.0)
            f.pressure_pa += low_m * pa_per_m
            if o.sensor_noise:
                f.pressure_pa += self.rng.gauss(0, BARO_NOISE_M) * pa_per_m
        if "baro_stuck" in faults:
            f.pressure_pa = self.frozen.setdefault("baro", f.pressure_pa)
        else:
            self.frozen.pop("baro", None)
        info["baro_low_m"] = low_m

        # compass: rotated, noisy, disturbed by the motor current
        if o.mag_rotate:
            c, s = math.cos(math.radians(o.mag_rotate)), math.sin(math.radians(o.mag_rotate))
            f.mag[0], f.mag[1] = f.mag[0] * c - f.mag[1] * s, f.mag[0] * s + f.mag[1] * c
        k = MAG_SCALE / 1051.0          # the T-28's figures are against its field of 1051 counts
        if o.sensor_noise and armed:
            for i in range(3):
                f.mag[i] += self.rng.gauss(0, MAG_NOISE[i]) * k
        if o.mag_current and armed:
            # the T-28's motor current from its command and airspeed, and its compass moved per ampere
            m = max(motor_us - 1000.0, 0.0) / 1000.0
            vv = airspeed / 20.0
            amp = max(0.3, 3.98 - 8.08 * m + 92.45 * m * m - 14.4 * m * m * m - 1.12 * vv - 14.38 * m * vv)
            f.mag[0] += 15.92 * amp * k
            f.mag[1] += (-13.52 * amp - 47.0) * k
            f.mag[2] += (9.42 * amp - 4.0) * k
        if "mag_zero" in faults:
            f.mag = [0.0, 0.0, 0.0]

        # airspeed, current, rangefinder
        if o.no_pitot:
            f.flags &= ~sf.AIRSPEED
        if "pitot_stuck" in faults:
            f.airspeed_cms = STUCK_PITOT_CMS
        if "pitot_failure" in faults:
            f.flags |= sf.PITOT_FAILURE
        if o.current_sensor:
            f.flags |= sf.CURRENT_SENSOR
        if o.rangefinder:
            f.flags |= sf.RANGEFINDER
            f.range_cm = sf.NO_RANGE
            # on the wheels X-Plane gives 0: a rangefinder reads its own height there
            if agl is not None and agl <= RANGEFINDER_MAX_M and "rangefinder_failure" not in faults:
                r = max(agl, 0.0) * 100 + o.range_offset + (self.rng.gauss(0.0, o.range_noise) if o.range_noise else 0.0)
                if r >= o.range_min:
                    f.range_cm = max(0, int(r))
        info["range_cm"] = f.range_cm
        return info

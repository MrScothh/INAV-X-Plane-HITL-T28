"""The MSP_SIMULATOR frame INAV reads in HITL (fc_msp.c, readMspSimulatorValues) and its reply."""
import struct
from dataclasses import dataclass, field

ENABLE = 1 << 0
SIMULATE_BATTERY = 1 << 1
MUTE_BEEPER = 1 << 2
USE_IMU = 1 << 3
HAS_NEW_GPS_DATA = 1 << 4
EXT_BATTERY_VOLTAGE = 1 << 5
AIRSPEED = 1 << 6
EXTENDED_FLAGS = 1 << 7
GPS_TIMEOUT = 1 << 8
PITOT_FAILURE = 1 << 9
CURRENT_SENSOR = 1 << 10
SIM_RC_INPUT = 1 << 11
RANGEFINDER = 1 << 12
FAILSAFE_TRIGGERED = 1 << 13
OUTPUTS = 1 << 15                # format 3: the reply carries the mixer's motor and servo outputs (#12326)

RC_CHANNELS = 8
NO_RANGE = 0xFFFF


def clamp16(v):
    return int(max(-32768, min(32767, round(v))))


def clampu16(v):
    return int(max(0, min(65535, round(v))))


@dataclass
class SimFrame:
    """One frame of simulated sensors, in INAV's units and body axes."""
    flags: int = ENABLE
    gps_fix: int = 2
    gps_sats: int = 16
    lat: int = 0                # 1e-7 degrees
    lon: int = 0
    alt_cm: int = 0
    groundspeed_cms: int = 0
    course_dd: int = 0          # decidegrees
    vel_ned_cms: tuple = (0, 0, 0)
    roll_dd: int = 0            # INAV's attitude, decidegrees
    pitch_dd: int = 0
    yaw_dd: int = 0
    acc_mg: list = field(default_factory=lambda: [0.0, 0.0, 1000.0])   # milli-g, level and still: 0, 0, 1000
    gyro_dps: list = field(default_factory=lambda: [0.0, 0.0, 0.0])   # deg/s
    pressure_pa: float = 101325.0
    mag: list = field(default_factory=lambda: [16000.0, 0.0, 0.0])    # INAV divides by 20
    vbat_dv: int = 126          # decivolts
    airspeed_cms: int = 0
    range_cm: int = NO_RANGE
    current_da: int = 0         # deciamperes
    rc: list = None             # RC_CHANNELS values in us, with SIM_RC_INPUT
    rssi: int = 1023

    def encode(self, version=3):
        """Format 3 (INAV 9.1 and later): the extended frame with rangefinder, current and RC. Format 2 (INAV 8 and
        9.0): one flag byte, the same sensors, the high flag byte at the end; no rangefinder, current, RC or outputs."""
        flags = self.flags | EXTENDED_FLAGS | EXT_BATTERY_VOLTAGE
        if version == 2:
            out = struct.pack("<BB", 2, flags & 0xFF)
        else:
            if self.rc is not None:
                flags |= SIM_RC_INPUT
            out = struct.pack("<BH", 3, flags & 0xFFFF)
        out += struct.pack("<BBiiihhhhh", self.gps_fix, self.gps_sats, self.lat, self.lon, self.alt_cm,
                           clamp16(self.groundspeed_cms), clamp16(self.course_dd), *(clamp16(v) for v in self.vel_ned_cms))
        out += struct.pack("<9h", clamp16(self.roll_dd), clamp16(self.pitch_dd), clamp16(self.yaw_dd),
                           *(clamp16(v) for v in self.acc_mg), *(clamp16(v * 16) for v in self.gyro_dps))
        out += struct.pack("<i3h", int(round(self.pressure_pa)), *(clamp16(v) for v in self.mag))
        out += struct.pack("<BH", max(0, min(255, int(self.vbat_dv))), clampu16(self.airspeed_cms))
        if version == 2:
            return out + bytes([(flags & (GPS_TIMEOUT | PITOT_FAILURE)) >> 8])
        out += struct.pack("<HH", clampu16(self.range_cm), clampu16(self.current_da))
        if self.rc is not None:
            rc = [int(c) for c in self.rc[:RC_CHANNELS]] + [1500] * max(0, RC_CHANNELS - len(self.rc))
            out += struct.pack("<%dH" % (RC_CHANNELS + 1), *rc, self.rssi)
        return out

    @classmethod
    def decode(cls, payload):
        """A frame as the INAV X-Plane plugin (format 2) or a bridge (format 3) sends it."""
        version = payload[0]
        if version == 3:
            flags = struct.unpack_from("<H", payload, 1)[0]
            i = 3
        elif version == 2:
            flags = payload[1]
            i = 2
        else:
            raise ValueError("MSP_SIMULATOR format %d" % version)
        f = cls(flags=flags)
        (f.gps_fix, f.gps_sats, f.lat, f.lon, f.alt_cm, f.groundspeed_cms, f.course_dd, vn, ve, vd) = \
            struct.unpack_from("<BBiiihhhhh", payload, i)
        f.vel_ned_cms = (vn, ve, vd)
        i += 24
        v = struct.unpack_from("<9h", payload, i)
        f.roll_dd, f.pitch_dd, f.yaw_dd = v[0:3]
        f.acc_mg = [float(x) for x in v[3:6]]
        f.gyro_dps = [x / 16.0 for x in v[6:9]]
        i += 18
        pressure, mx, my, mz = struct.unpack_from("<i3h", payload, i)
        f.pressure_pa, f.mag = float(pressure), [float(mx), float(my), float(mz)]
        i += 10
        if flags & EXT_BATTERY_VOLTAGE:
            f.vbat_dv = payload[i]
            i += 1
        if flags & (AIRSPEED | EXTENDED_FLAGS):
            f.airspeed_cms = struct.unpack_from("<H", payload, i)[0]
            i += 2
        if version == 3:
            if len(payload) >= i + 4:
                f.range_cm, f.current_da = struct.unpack_from("<HH", payload, i)
                i += 4
            if flags & SIM_RC_INPUT and len(payload) >= i + 2 * (RC_CHANNELS + 1):
                v = struct.unpack_from("<%dH" % (RC_CHANNELS + 1), payload, i)
                f.rc, f.rssi = list(v[:RC_CHANNELS]), v[RC_CHANNELS]
        elif flags & EXTENDED_FLAGS and len(payload) > i:
            f.flags |= payload[i] << 8
        return f


    @classmethod
    def feeding(cls, payload):
        """A frame that feeds INAV, decoded; None for a stop frame (the X-Plane plugin's is two bytes) or one too short
        to read, which go to INAV as they are."""
        head = 2 if payload[0] == 2 else 3
        if len(payload) < head or not (payload[1] if head == 2 else struct.unpack_from("<H", payload, 1)[0]) & ENABLE:
            return None
        try:
            return cls.decode(payload)
        except (struct.error, ValueError):
            return None


@dataclass
class SimReply:
    """INAV's answer: its stabilised outputs (-500..500, throttle -500 when disarmed), one debug value, its attitude,
    the mixer's outputs in us if asked for with OUTPUTS and known to the firmware (else None), then the OSD data."""
    roll: int
    pitch: int
    yaw: int
    throttle: int
    debug_index: int
    debug_value: int
    armed: bool
    airplane: bool
    attitude_dd: tuple
    motors: list = None
    servos: list = None
    osd: bytes = b""

    @classmethod
    def decode(cls, payload, outputs=False):
        """outputs: the frame asked for them (format 3 with OUTPUTS); not looked for otherwise, as the OSD data of
        INAV 7 and older had no 255 in front"""
        if len(payload) < 13:
            return None
        roll, pitch, yaw, throttle = struct.unpack_from("<4h", payload)
        index = payload[8]
        value = struct.unpack_from("<i", payload, 9)[0]
        attitude = struct.unpack_from("<3h", payload, 13) if len(payload) >= 19 else (0, 0, 0)
        reply = cls(roll, pitch, yaw, throttle, index & 7, value, bool(index & 64), bool(index & 128), attitude)
        i = 19
        # the OSD data starts with 255, a count never does
        if outputs and len(payload) > i and payload[i] != 255:
            n = payload[i]
            if len(payload) >= i + 2 + 2 * n:
                motors = list(struct.unpack_from("<%dh" % n, payload, i + 1))
                j = i + 1 + 2 * n
                m = payload[j]
                if len(payload) >= j + 1 + 2 * m:
                    reply.motors, reply.servos = motors, list(struct.unpack_from("<%dh" % m, payload, j + 1))
                    i = j + 1 + 2 * m
        reply.osd = bytes(payload[i:])
        return reply

    @property
    def throttle_us(self):
        return 1500 + self.throttle


LEAVE_HITL = bytes([2, 0])   # format 2 with no flags: INAV 8 and later leave HITL (9.1 and later also disarm)

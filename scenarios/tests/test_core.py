"""The core's tests, the same file in both repositories (python -m unittest discover tests)."""
import argparse
import struct
import unittest

from inavsim import faults, plans
from inavsim import simframe as sf
from inavsim.sensors import SensorModel, Truth


def options(**kw):
    o = dict(sensor_noise=False, use_imu=False, rangefinder=False, current_sensor=False, no_pitot=False, gps_delay=0.0,
             mag_rotate=0.0, mag_current=False, baro_error=0.0, baro_ground=None, baro_noise=None, seed=1,
             range_offset=0.0, range_min=0.0, range_noise=0.0)
    o.update(kw)
    return argparse.Namespace(**o)


def truth(**kw):
    t = dict(time=1.0, lat=45.0, lon=9.0, alt_asl=100.0, agl=5.0, roll_dd=100, pitch_dd=-50, yaw_dd=900,
             acc_mg=(10.0, -20.0, 990.0), gyro_dps=(1.5, -2.0, 3.25), vel_ned=(5.0, 1.0, -0.5), groundspeed=5.1,
             course_deg=11.0, airspeed=12.0, vbat=16.2, current=8.5)
    t.update(kw)
    return Truth(**t)


class Frame(unittest.TestCase):
    def test_roundtrip(self):
        f = SensorModel(options()).base_frame(truth(), 0.0)
        f.rc = [1500, 1500, 1000, 1500, 2000, 1000, 1000, 1000]
        g = sf.SimFrame.decode(f.encode())
        self.assertEqual((g.lat, g.lon, g.alt_cm), (f.lat, f.lon, f.alt_cm))
        self.assertEqual((g.roll_dd, g.pitch_dd, g.yaw_dd), (100, -50, 900))
        self.assertEqual(g.gyro_dps, [1.5, -2.0, 3.25])
        self.assertEqual(g.rc, f.rc)
        self.assertEqual(g.vbat_dv, 162)
        self.assertEqual(g.airspeed_cms, 1200)
        self.assertTrue(g.flags & sf.HAS_NEW_GPS_DATA and g.flags & sf.SIM_RC_INPUT)
        self.assertTrue(g.flags & sf.SIMULATE_BATTERY)          # the simulator's voltage, or INAV has no cells

    def test_plugin_format2(self):
        # the X-Plane plugin's frame: format 2, one flag byte, airspeed and the high flag byte
        flags = sf.ENABLE | sf.HAS_NEW_GPS_DATA | sf.EXT_BATTERY_VOLTAGE | sf.AIRSPEED | sf.EXTENDED_FLAGS
        p = struct.pack("<BB", 2, flags) + struct.pack("<BBiiihhhhh", 2, 12, 450000000, 90000000, 10000, 500, 900, 1, 2, 3)
        p += struct.pack("<9h", 10, 20, 30, 0, 0, 1000, 16, 32, 48) + struct.pack("<i3h", 100000, 16000, 0, 0)
        p += struct.pack("<BH", 150, 1234) + bytes([(sf.PITOT_FAILURE >> 8)])
        g = sf.SimFrame.decode(p)
        self.assertEqual(g.gps_sats, 12)
        self.assertEqual(g.gyro_dps, [1.0, 2.0, 3.0])
        self.assertEqual(g.airspeed_cms, 1234)
        self.assertTrue(g.flags & sf.PITOT_FAILURE)

    def test_plugin_battery_choice_kept(self):
        # a plugin frame without SIMULATE_BATTERY (its battery emulation off) keeps it off through the tool
        f = sf.SimFrame(flags=sf.ENABLE)
        g = sf.SimFrame.decode(sf.SimFrame.decode(f.encode()).encode())
        self.assertFalse(g.flags & sf.SIMULATE_BATTERY)

    def test_reply(self):
        p = struct.pack("<4hBi3h", 10, -20, 30, 200, 3 | 64 | 128, -7, 11, 22, 33)
        r = sf.SimReply.decode(p)
        self.assertEqual((r.roll, r.throttle_us, r.debug_index, r.debug_value), (10, 1700, 3, -7))
        self.assertTrue(r.armed and r.airplane)
        self.assertIsNone(r.motors)

    def test_reply_outputs(self):
        # #12326: motor count, motors, servo count, servos, then the OSD data that starts with 255
        head = struct.pack("<4hBi3h", 0, 0, 0, 0, 64, 0, 1, 2, 3)
        osd = bytes([255, 16, 30, 0, 0, 0])
        with_outputs = head + struct.pack("<B4hB3h", 4, 1100, 1200, 1300, 1400, 3, 1500, 1000, 2000) + osd
        r = sf.SimReply.decode(with_outputs, True)
        self.assertEqual(r.attitude_dd, (1, 2, 3))
        self.assertEqual(r.motors, [1100, 1200, 1300, 1400])
        self.assertEqual(r.servos, [1500, 1000, 2000])
        self.assertEqual(r.osd, osd)
        # an airplane without motors in the mixer, and a firmware that ignores the flag
        r = sf.SimReply.decode(head + struct.pack("<BB2h", 0, 2, 1500, 1600) + osd, True)
        self.assertEqual((r.motors, r.servos, r.osd), ([], [1500, 1600], osd))
        r = sf.SimReply.decode(head + osd, True)
        self.assertEqual((r.motors, r.servos, r.osd), (None, None, osd))
        r = sf.SimReply.decode(head, True)
        self.assertEqual((r.motors, r.osd), (None, b""))
        # not asked for: never looked for (INAV 7's OSD data had no 255 in front)
        r = sf.SimReply.decode(with_outputs)
        self.assertEqual((r.motors, r.osd), (None, with_outputs[19:]))
        # cut short: no outputs, and no OSD read from the middle of them
        r = sf.SimReply.decode(head + struct.pack("<B2h", 4, 1100, 1200), True)
        self.assertIsNone(r.motors)
        self.assertNotEqual(r.osd[:1], bytes([255]))

    def test_format2(self):
        # INAV 8 and 9.0: one flag byte, vbat and airspeed, the high flag byte with GPS_TIMEOUT and PITOT_FAILURE only
        f = SensorModel(options()).base_frame(truth(), 0.0)
        f.flags |= sf.GPS_TIMEOUT | sf.RANGEFINDER | sf.OUTPUTS
        f.rc = [1500] * 8
        p = f.encode(2)
        self.assertEqual((len(p), p[0], p[-1]), (58, 2, sf.GPS_TIMEOUT >> 8))
        g = sf.SimFrame.decode(p)
        self.assertEqual((g.lat, g.roll_dd, g.vbat_dv, g.airspeed_cms), (f.lat, f.roll_dd, 162, 1200))
        self.assertTrue(g.flags & sf.GPS_TIMEOUT and not g.flags & sf.OUTPUTS)
        self.assertIsNone(g.rc)
        self.assertEqual(sf.LEAVE_HITL, bytes([2, 0]))

    def test_wire(self):
        from inavsim.runner import Wire
        self.assertEqual((Wire((9, 0, 1)).fmt, Wire((9, 1, 0)).fmt, Wire((10, 0, 0)).fmt, Wire(None).fmt), (2, 3, 3, 3))
        f = sf.SimFrame()
        f.rc = [1500, 1500, 1000, 1500, 2000, 1000, 1000, 1000]
        w = Wire((8, 0, 1))
        sticks = struct.pack("<8H", *f.rc)
        self.assertIn(sticks, w.frame(f, 10.0))                         # the sticks over MSP_SET_RAW_RC
        self.assertNotIn(sticks, w.frame(f, 10.05))                     # unchanged: not again so soon
        self.assertIn(sticks, w.frame(f, 10.15))                        # but before INAV's 200 ms run out
        f.rc[2] = 1234.6                                                    # a plan's ramp gives floats
        ramp = struct.pack("<8H", 1500, 1500, 1235, 1500, 2000, 1000, 1000, 1000)
        self.assertNotIn(ramp, w.frame(f, 10.16))                       # a ramp waits 40 ms
        self.assertIn(ramp, w.frame(f, 10.2))
        f.rc[4] = 1000                                                      # a switch goes at once
        self.assertIn(struct.pack("<8H", 1500, 1500, 1235, 1500, 1000, 1000, 1000, 1000), w.frame(f, 10.21))
        f.rc[4] = 2000
        f.rc[2] = 1000
        f.flags |= sf.FAILSAFE_TRIGGERED
        self.assertNotIn(sticks, Wire((8, 0, 1)).frame(f))                # the radio lost: no sticks
        self.assertEqual(Wire((9, 1, 0)).frame(f)[8], 3)                 # format 3 after the MSP v2 header

    def test_feeding(self):
        # the X-Plane plugin's stop frame (two bytes) and cut frames pass, frames that feed INAV are decoded
        f = sf.SimFrame(flags=sf.ENABLE)
        self.assertIsNone(sf.SimFrame.feeding(bytes([2, 0])))
        self.assertIsNone(sf.SimFrame.feeding(sf.LEAVE_HITL))
        self.assertIsNone(sf.SimFrame.feeding(bytes([3, 0, 0])))
        self.assertIsNone(sf.SimFrame.feeding(f.encode()[:20]))
        self.assertIsNone(sf.SimFrame.feeding(bytes([3, 1])))
        self.assertEqual(sf.SimFrame.feeding(f.encode(2)).flags & sf.ENABLE, sf.ENABLE)
        self.assertEqual(sf.SimFrame.feeding(f.encode()).flags & sf.ENABLE, sf.ENABLE)

    def test_outputs_flag_through_a_bridge(self):
        f = sf.SimFrame(flags=sf.ENABLE | sf.OUTPUTS)
        self.assertTrue(sf.SimFrame.decode(f.encode()).encode()[2] & 0x80)


class Errors(unittest.TestCase):
    def test_faults_and_rangefinder(self):
        m = SensorModel(options(rangefinder=True))
        t = truth()
        f = m.base_frame(t, 0.0)
        m.apply(f, t, 0.0, {"gps_lost": 0.0, "mag_zero": 0.0}, 1500, True)
        self.assertTrue(f.flags & sf.GPS_TIMEOUT)
        self.assertFalse(f.flags & sf.HAS_NEW_GPS_DATA)
        self.assertEqual(f.mag, [0.0, 0.0, 0.0])
        self.assertEqual(f.range_cm, 500)

    def test_rangefinder_model(self):
        # mounted 30 cm high and blind under 45 cm: 5 m reads 530, 0.1 m (40) nothing, 0.2 m 50; noise moves it
        m = SensorModel(options(rangefinder=True, range_offset=30.0, range_min=45.0))
        for agl, want in ((5.0, 530), (0.1, sf.NO_RANGE), (0.2, 50), (0.0, sf.NO_RANGE)):
            t = truth(agl=agl)
            f = m.base_frame(t, 0.0)
            m.apply(f, t, 0.0, {}, 1500, True)
            self.assertEqual(f.range_cm, want)
        m = SensorModel(options(rangefinder=True, range_offset=12.0))        # on the wheels: its own height
        t = truth(agl=0.0)
        f = m.base_frame(t, 0.0)
        m.apply(f, t, 0.0, {}, 1500, True)
        self.assertEqual(f.range_cm, 12)
        m = SensorModel(options(rangefinder=True, range_noise=2.0))
        values = set()
        for _ in range(20):
            t = truth(agl=1.0)
            f = m.base_frame(t, 0.0)
            m.apply(f, t, 0.0, {}, 1500, True)
            values.add(f.range_cm)
        self.assertTrue(len(values) > 3 and all(90 <= v <= 110 for v in values))

    def test_gps_delay(self):
        m = SensorModel(options(gps_delay=0.3))
        first = None
        for k in range(10):
            t = truth(lat=45.0 + k * 1e-5)
            f = m.base_frame(t, k * 0.1)
            m.apply(f, t, k * 0.1, {}, 1000, False)
            if k == 0:
                first = f.lat
            if k == 3:
                self.assertEqual(f.lat, first)       # 0.3 s late: the fix of k = 0

    def test_baro_error(self):
        m = SensorModel(options(baro_error=0.03))
        t = truth(airspeed=20.0)
        f = m.base_frame(t, 0.0)
        p0 = f.pressure_pa
        info = m.apply(f, t, 0.0, {}, 1000, False)
        self.assertAlmostEqual(info["baro_low_m"], 12.0)
        self.assertGreater(f.pressure_pa, p0)       # reads low: more pressure


class Schedule(unittest.TestCase):
    def test_parse_and_timing(self):
        s = faults.Schedule(faults.parse(["gps_lost@10+5,failsafe@state:4"]))
        quiet = lambda *_: None
        self.assertEqual(s.active(0.0, None, 0, quiet), {})
        self.assertIn("gps_lost", s.active(10.0, 10.0, 0, quiet))
        self.assertNotIn("gps_lost", s.active(15.5, 15.5, 0, quiet))
        self.assertIn("failsafe", s.active(16.0, 16.0, 4, quiet))


class Plans(unittest.TestCase):
    def test_every_plan_ends(self):
        for name in plans.PLANS:
            plan = plans.build(name)
            self.assertEqual(plan[-1][1], "end", name)
            self.assertEqual([s[0] for s in plan], sorted(s[0] for s in plan), name)
            rc, lost, phase = plans.sticks(plan, 0.0, False)
            self.assertEqual(len(rc), 8)
            self.assertEqual(rc[4], 2000)             # armed: the switch stays up

    def test_autotune_climbs_back_with_the_plans_throttle(self):
        plan = plans.build("autotune", {"climb_throttle": 1650, "gear_up_ch7": 1000})
        t = next(s[0] for s in plan if s[6].get("autotune")) + 0.1
        memo = {}
        rc, _, phase = plans.sticks(plan, t, False, 30.0, memo)          # under tune_min_agl: climbs back
        self.assertEqual((phase, rc[2], rc[6], rc[7]), ("height back", 1650, 1000, 1500))
        rc, _, phase = plans.sticks(plan, t, False, 70.0, memo)          # still under 60 + 25: keeps climbing
        self.assertEqual(phase, "height back")
        rc, _, phase = plans.sticks(plan, t, False, 90.0, memo)
        self.assertNotEqual(phase, "height back")

    def test_hover_climb_manual(self):
        # the climb in ANGLE (channel 6 low) on the throttle stick, then POSHOLD (middle)
        plan = plans.build("hover_land", {"hover_climb_manual": 1, "hover_climb": 1650})
        rc, _, phase = plans.sticks(plan, 2.0, False)
        self.assertEqual((phase, rc[2], rc[5]), ("climb", 1650, 1000))
        rc, _, phase = plans.sticks(plan, 30.0, False)
        self.assertEqual((phase, rc[2], rc[5]), ("land", 1000, 1500))



class Proxy(unittest.TestCase):
    def test_splitter_keeps_frames_whole(self):
        from inavsim import msp
        a = msp.request_v2(msp.MSP_SIMULATOR, b"\x02\x01" + bytes(60))
        b = b"$M<\x00\x65\x65"
        s = msp.Splitter()
        out = s.feed(b"junk" + a[:7]) + s.feed(a[7:] + b)
        self.assertEqual([(v, c, raw) for v, d, c, p, raw in out], [(2, msp.MSP_SIMULATOR, a), (1, 101, b)])


def encode_osd(screen, rows, cols, y, x, budget=80):
    """INAV's mspWriteSimulatorOSD in Python: one piece of the screen from (y, x); returns (bytes, next y, next x)."""
    out = bytearray([255, rows, cols, y, x])
    high = blink = False
    count_bytes = 0
    processed = rows
    while count_bytes < budget:
        count, last, blink1 = 0, 0, False
        while True:
            c = screen[y][x] & 0x1FF or 32
            b2 = bool(screen[y][x] & 0x200)
            if count == 0:
                last, blink1 = c, b2
            elif last != c or b2 != blink1 or count == 63:
                break
            count += 1
            x += 1
            if x == cols:
                x, y, processed = 0, y + 1, processed - 1
                if y == rows:
                    y = 0
        cmd = 0
        if blink1 != blink:
            cmd |= 128
            blink = blink1
        if (last > 255) != high:
            cmd |= 64
            high = last > 255
        if count == 1 and cmd == 64:
            out += bytes([255, last & 0xFF])
            count_bytes += 2
        elif count > 2 or cmd or last in (255, 0x100, 0x1FF):
            out += bytes([0, cmd | count, last & 0xFF])
            count_bytes += 3
        elif count == 2:
            out += bytes([last & 0xFF] * 2)
            count_bytes += 2
        else:
            out += bytes([last & 0xFF])
            count_bytes += 1
        if processed <= 0:
            break
    out += bytes([0, 0])
    return bytes(out), y, x


class Osd(unittest.TestCase):
    def test_pieces_build_the_screen(self):
        import random
        from inavsim.osd import Screen
        rnd = random.Random(4)
        rows, cols = 20, 53
        screen = [[32] * cols for _ in range(rows)]
        for _ in range(300):
            r, c = rnd.randrange(rows), rnd.randrange(cols)
            screen[r][c] = rnd.choice([65, 66, 0x10A, 0x1FF, 255, 0x100]) | (0x200 if rnd.random() < 0.2 else 0)
        s = Screen()
        y = x = 0
        for _ in range(200):
            data, y, x = encode_osd(screen, rows, cols, y, x)
            self.assertTrue(s.feed(data))
        want = [((c & 0x1FF) or 32) | (c & 0x200) for row in screen for c in row]
        self.assertEqual(s.chars, want)

    def test_no_osd(self):
        from inavsim.osd import Screen
        self.assertFalse(Screen().feed(bytes([255, 0])))

    def test_mcm_font(self):
        import os
        import tempfile
        from inavsim.osd import read_mcm
        # glyph 0: first row black, white, transparent, transparent then transparent; glyph 1 all white
        glyph0 = ["00100101"] + ["01010101"] * 63
        glyph1 = ["10101010"] * 54 + ["01010101"] * 10
        fd, path = tempfile.mkstemp(suffix=".mcm")
        with os.fdopen(fd, "w") as f:
            f.write("\n".join(["MAX7456"] + glyph0 + glyph1) + "\n")
        try:
            g = read_mcm(path)
        finally:
            os.remove(path)
        self.assertEqual(len(g), 2)
        self.assertEqual(len(g[0]), 12 * 18)
        self.assertEqual(list(g[0][:5]), [0, 1, 2, 2, 2])
        self.assertEqual(set(g[1]), {1})


class Feed(unittest.TestCase):
    def test_stall_sends_the_last_state_standing_still(self):
        from inavsim import runner
        states, timeouts, clock = [truth(time=1.0), None, None, truth(time=1.1)], [], [0.0]

        class Backend:
            def wait_state(self, timeout):
                timeouts.append(timeout)
                clock[0] += 0.004 if states[0] is not None else timeout
                return states.pop(0)
        feed = runner.StateFeed(Backend(), truth(time=0.9), 0.0)
        got = [feed.next(lambda: clock[0]) for _ in range(4)]
        self.assertEqual([stalled for _, stalled in got], [False, True, True, False])
        self.assertEqual(got[1][0].gyro_dps, (0.0, 0.0, 0.0))
        self.assertEqual((got[1][0].time, got[3][0].time), (1.0, 1.1))
        self.assertEqual(timeouts[0], runner.STALL_S)

    def test_a_slower_simulator_is_not_a_stalled_one(self):
        from inavsim import runner
        clock, due = [0.0], [0.025]

        class Backend:
            def wait_state(self, timeout):       # a state every 25 ms, slower than the first threshold of 20
                if clock[0] + timeout < due[0]:
                    clock[0] += timeout
                    return None
                clock[0] = due[0]
                due[0] += 0.025
                return truth()
        feed = runner.StateFeed(Backend(), truth(), 0.0)
        got = [feed.next(lambda: clock[0])[1] for _ in range(400)]
        self.assertTrue(any(got[:10]))
        self.assertFalse(any(got[-200:]))

    def test_no_new_fix_while_stalled(self):
        m = SensorModel(options())
        self.assertFalse(m.base_frame(truth(), 10.0, gps=False).flags & sf.HAS_NEW_GPS_DATA)
        self.assertTrue(m.base_frame(truth(), 10.0).flags & sf.HAS_NEW_GPS_DATA)


class LeaveHitl(unittest.TestCase):
    def test_disarms_closes_stats_and_leaves(self):
        from inavsim import msp, runner
        from inavsim import simframe as sf

        class FakeLink:
            def __init__(self, version):
                self.sent = []
                self.wire = runner.Wire(version)

            def send(self, cmd, payload=b""):
                self.sent.append((cmd, payload))

            def write(self, data):
                self.sent += [(cmd, payload) for _, _, cmd, payload, _ in msp.Splitter().feed(data)]

            def receive(self, cmd, wait_s):
                # INAV's reply: disarmed (attitude and the rest zero)
                return bytes(19) if cmd == msp.MSP_SIMULATOR else None

            def request(self, cmd, payload=b"", wait_s=0.5):
                self.send(cmd, payload)
                return struct.pack("<HHHHI", 0, 0, 0, 0, 0)         # MSP2_INAV_STATUS: not armed

        for version in ((10, 0, 0), (9, 0, 1)):
            link = FakeLink(version)
            frame = sf.SimFrame(flags=sf.ENABLE)
            frame.rc = [1500] * 8
            runner.leave_hitl(link, frame, True, lambda text: None, wait_s=0.2)
            sims = [p for c, p in link.sent if c == msp.MSP_SIMULATOR]
            self.assertEqual(sims[-1], sf.LEAVE_HITL)
            self.assertIn(msp.MSP2_INAV_STATUS, [c for c, _ in link.sent])
            if version >= (9, 1):
                self.assertTrue(any(sf.SimFrame.decode(p).rc[1] == 2000 for p in sims[:-1]))   # pitch up: stats closed
            else:
                self.assertEqual({p[0] for p in sims[:-1]}, {2})
                sticks = [struct.unpack("<8H", p) for c, p in link.sent if c == runner.MSP_SET_RAW_RC]
                self.assertTrue(sticks and sticks[-1][1] == 2000)


class Still(unittest.TestCase):
    def test_nothing_moves(self):
        truth = Truth(time=1.0, lat=45.0, lon=9.0, alt_asl=100.0, roll_dd=300, pitch_dd=-100, yaw_dd=900,
                      acc_mg=(50.0, -400.0, 300.0), gyro_dps=(-77.0, 40.0, 3.0), vel_ned=(5.0, 0.0, 0.0))
        still = truth.still()
        self.assertEqual(still.gyro_dps, (0.0, 0.0, 0.0))
        self.assertAlmostEqual(sum(a * a for a in still.acc_mg) ** 0.5, 1000.0, 3)
        self.assertEqual((still.roll_dd, still.vel_ned, truth.gyro_dps[0]), (300, (5.0, 0.0, 0.0), -77.0))
        level = Truth(time=1.0, lat=45.0, lon=9.0, alt_asl=100.0, yaw_dd=1234, acc_mg=(0.0, 0.0, 900.0)).still()
        for a, b in zip(level.acc_mg, (0.0, 0.0, 1000.0)):
            self.assertAlmostEqual(a, b, 6)


class BoardSensors(unittest.TestCase):
    def test_a_rangefinder_gets_readings(self):
        from inavsim import msp, runner

        class FakeLink:
            def request(self, cmd, payload=b"", wait_s=0.5):
                return struct.pack("<HHHHBI", 0, 0, 1 | 4 | 16, 0, 0, 0) if cmd == msp.MSP2_INAV_STATUS else None
        found = runner.inav_sensors(FakeLink())
        self.assertEqual(found, 1 | 4 | 16)
        o, said = argparse.Namespace(rangefinder=False), []
        runner.match_sensors(o, found, said.append, "sim")
        self.assertTrue(o.rangefinder)
        self.assertEqual(len(said), 1)
        o = argparse.Namespace(rangefinder=False)
        runner.match_sensors(o, 1 | 4, said.append, "sim")          # no rangefinder: nothing sent
        self.assertFalse(o.rangefinder)
        o = argparse.Namespace(rangefinder=True)
        runner.match_sensors(o, found, said.append, "sim", 2)       # format 2 carries no rangefinder: a warning
        self.assertFalse(o.rangefinder)
        self.assertEqual(len(said), 2)


class AttitudeCheck(unittest.TestCase):
    def check(self, sensors, mag_rotate=0.0):
        from inavsim import runner
        return runner.AttitudeCheck(sensors, argparse.Namespace(mag_rotate=mag_rotate), lambda text: None, "sim")

    @staticmethod
    def reply(roll, pitch, yaw):
        return sf.SimReply.decode(bytes(13) + struct.pack("<3h", roll, pitch, yaw))

    def test_arms_once_the_attitude_agrees(self):
        frame = sf.SimFrame(flags=sf.ENABLE)
        frame.roll_dd, frame.pitch_dd, frame.yaw_dd = 5, 13, 3590
        check = self.check(sensors=1 | 4)                  # accelerometer and compass
        check.feed(frame, self.reply(5, 13, 2700), 1.0)
        self.assertIsNone(check.ready_at)                  # heading 89 deg off
        self.assertFalse(any(check.arm_switch(t / 10) for t in range(200)))
        self.assertIn("0/0/89 deg", check.why())
        check.feed(frame, self.reply(-10, 40, 20), 6.0)      # 3 deg across north
        self.assertEqual(check.ready_at, 6.0)
        self.assertFalse(check.arm_switch(6.5))
        self.assertTrue(check.arm_switch(7.5))

    def test_heading_ignored_without_a_compass_or_turned_on_purpose(self):
        frame = sf.SimFrame(flags=sf.ENABLE)
        for check in (self.check(sensors=1), self.check(sensors=1 | 4, mag_rotate=30.0)):
            check.feed(frame, self.reply(10, -10, 900), 2.0)
            self.assertEqual(check.ready_at, 2.0)
            self.assertTrue(check.arm_switch(4.5))       # never before 3 s into the flight
            self.assertFalse(check.arm_switch(2.5))


if __name__ == "__main__":
    unittest.main()

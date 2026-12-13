"""The flight loop, the same for every simulator: the simulator's state becomes INAV's sensors, INAV's outputs go back
to the simulator's model."""
import csv
import importlib.util
import os
import re
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

from . import cli
from . import osd as osdmod
from . import faults as faultmod
from . import msp
from . import plans as planmod
from . import priority
from . import simframe as sf
from .sensors import RANGEFINDER_MAX_M, SensorModel
from .site import restore_site, set_site_option
from .sitl import Sitl

ARMING_FLAGS = {2: "ARMED", 3: "WAS_EVER_ARMED", 4: "SIMULATOR_MODE_HITL", 5: "SIMULATOR_MODE_SITL", 6: "GEOZONE",
                7: "FAILSAFE_SYSTEM", 8: "NOT_LEVEL", 9: "SENSORS_CALIBRATING", 10: "SYSTEM_OVERLOADED",
                11: "NAVIGATION_UNSAFE", 12: "COMPASS_NOT_CALIBRATED", 13: "ACCELEROMETER_NOT_CALIBRATED",
                14: "ARM_SWITCH", 15: "HARDWARE_FAILURE", 16: "BOXFAILSAFE", 18: "RC_LINK", 19: "THROTTLE", 20: "CLI",
                21: "CMS_MENU", 22: "OSD_MENU", 23: "ROLLPITCH_NOT_CENTERED", 24: "SERVO_AUTOTRIM", 25: "OOM",
                26: "INVALID_SETTING", 27: "PWM_OUTPUT_ERROR", 28: "NO_PREARM", 29: "DSHOT_BEEPER", 30: "LANDING_DETECTED"}

LOG_COLUMNS = (["t", "physics_t", "phase", "armed", "lat", "lon", "alt_asl", "agl", "airspeed", "groundspeed",
                "vn", "ve", "vd",
                "roll", "pitch", "yaw", "ax", "ay", "az", "gx", "gy", "gz", "pressure", "baro_low_m", "new_gps",
                "range_cm", "faults", "out_roll", "out_pitch", "out_yaw", "out_throttle", "rc_throttle",
                "inav_roll", "inav_pitch", "inav_yaw"] + ["debug%d" % i for i in range(8)] + ["sim_channels"])


class Console:
    def __init__(self, quiet=False):
        self.t0 = time.monotonic()
        self.quiet = quiet

    def __call__(self, text):
        print("%7.1f %s" % (time.monotonic() - self.t0, text), flush=True)


def wait_boot(link, log, up_s=4.0, wait_s=20.0):
    """Wait until INAV has been up for up_s: its gyro calibrates for 2 s after boot, and in HITL INAV skips its gyro
    update, calibration included, so HITL entered before then leaves it calibrating for good (never armable)."""
    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        d = link.request(msp.MSP2_INAV_MISC2, b"", 0.5)
        if d and len(d) >= 4 and struct.unpack_from("<I", d)[0] >= up_s:
            return True
        time.sleep(0.2)
    log("WARNING: INAV's uptime unknown (no MSP2_INAV_MISC2 answer)")
    return False


def wait_calibrated(link, log, up_s=15.0):
    """A flight controller: its boot calibrations finished before HITL starts. In HITL INAV skips the gyro, baro,
    accelerometer and compass updates, so a calibration still running then never ends (SENSORS_CALIBRATING for good).
    Waits until INAV has been up for up_s at most: past that what is left (gravity on a board not level) finishes on
    the simulator's data."""
    while True:
        st = link.request(msp.MSP2_INAV_STATUS, b"", 0.5)
        if st and len(st) >= 13 and not struct.unpack_from("<I", st, 9)[0] & (1 << 9):
            return True
        d = link.request(msp.MSP2_INAV_MISC2, b"", 0.5)
        if not d or len(d) < 4 or struct.unpack_from("<I", d)[0] >= up_s:
            log("INAV still calibrating %.0f s after its start: HITL begins anyway" % up_s)
            return False
        time.sleep(0.2)


ARM_TIMEOUT_S = 60.0
FEATURE_GPS = 1 << 7
GPS_FEATURE_OFF = ("INAV turned its GPS feature off at boot, so it ignores the simulated GPS: give the GPS function "
                   "to a serial port, or set gps_provider = MSP")
STALL_S = 0.02          # RealFlight sends a state every 3-4 ms
LANDED_ARMED_S = 30.0
SENSOR_MAG, SENSOR_RANGEFINDER = 1 << 2, 1 << 4      # MSP2_INAV_STATUS's sensor bits (packSensorStatus)


MSP_FC_VERSION = 3
HITL_MULTIROTOR_FPS = 150      # measured: a quad tipped over at 100 frames/s on a TBS Lucid H7, flew at 230
MSP_SET_RAW_RC = 200
FAKE_RANGEFINDER = re.compile(r"set\s+rangefinder_hardware\s*=\s*fake", re.IGNORECASE)


class Wire:
    """How this INAV takes the frames: format 3 from INAV 9.1; format 2 before, with the sticks over MSP_SET_RAW_RC
    (receiver_type MSP) and the radio lost by holding them back. A board without the HITL serial changes answers
    about one MSP command per serial run: the sticks go only when they change, and often enough for the MSP
    receiver, which calls the radio lost after 200 ms; a ramp of a plan waits RC_MIN_S between sends, the switches
    (channel 5 on) do not."""
    RC_REFRESH_S = 0.1
    RC_MIN_S = 0.04

    def __init__(self, version):
        self.version = version
        self.fmt = 3 if version is None or version >= (9, 1) else 2
        self.rc_sent, self.rc_at = None, 0.0

    def frame(self, frame, now=None):
        out = msp.request_v2(msp.MSP_SIMULATOR, frame.encode(self.fmt))
        if self.fmt == 2 and frame.rc is not None and not frame.flags & sf.FAILSAFE_TRIGGERED:
            rc = [sf.clampu16(c) for c in frame.rc]
            now = time.monotonic() if now is None else now
            due = now - self.rc_at >= self.RC_REFRESH_S
            switched = self.rc_sent is None or rc[4:] != self.rc_sent[4:]
            if due or switched or (rc != self.rc_sent and now - self.rc_at >= self.RC_MIN_S):
                out += msp.request_v2(MSP_SET_RAW_RC, struct.pack("<%dH" % len(rc), *rc))
                self.rc_sent, self.rc_at = rc, now
        return out


def fc_version(target, baud, wait_s=15.0):
    """INAV's version (major, minor, patch), None without an answer; the link is closed again."""
    end = time.monotonic() + wait_s
    while True:
        try:
            link = msp.Link(target, baud)
            break
        except OSError:
            if time.monotonic() > end:
                return None
            time.sleep(0.5)
    try:
        for _ in range(3):
            v = link.request(MSP_FC_VERSION, b"", 1.0)
            if v and len(v) >= 3:
                return tuple(v[:3])
        return None
    finally:
        link.close()


def connect(o, log):
    """The INAV to fly: a SITL started here, a SITL already running, or a flight controller. Returns (link, sitl)."""
    sitl = None
    if o.sitl:
        sitl = Sitl(o.sitl, o.sitl_dir, o.sitl_port, log, o.sitl_wsl)
        sitl.start()
    try:
        return _connect(o, log, sitl)
    except BaseException:
        if sitl and not o.keep_sitl:
            sitl.stop()
        raise


def _connect(o, log, sitl):
    target = sitl.target if sitl else (o.tcp or o.port)
    wire = Wire(fc_version(target, o.baud))
    giving_rc = bool(getattr(o, "plan", None)) or getattr(o, "rc", None) == "sim"
    if wire.version is None:
        log("WARNING: INAV's version unknown (no answer to MSP_FC_VERSION): frame format 3, which INAV 8 and 9.0 reject")
    if wire.fmt == 2:
        log("INAV %d.%d.%d reads frame format 2 (9.1 and later read 3): %sno rangefinder or current sensor from the "
            "simulator" % (wire.version + ("the sticks over MSP_SET_RAW_RC with receiver_type MSP, " if giving_rc else "",)))
        o.current_sensor = False
    configs = list(o.config or [])
    if not o.port:
        here = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "configs")
        if getattr(o, "osd", None):
            # a flight controller has its own OSD; a SITL needs one configured to have a screen to send
            configs.append(os.path.join(here, "osd_sitl.txt"))
        if configs or sitl:
            # a SITL's own GPS driver, without which it drops the simulated GPS (not on a SITL of yours, unless asked)
            configs.insert(0, os.path.join(here, "sitl.txt"))
    if configs or (wire.fmt == 2 and giving_rc):
        # saved on a flight controller: its own configuration kept first
        backup = "inav_diff_before_%s.txt" % time.strftime("%Y%m%d_%H%M%S") if o.port else None
        lines = [line for path in configs for line in cli.read_lines(path)]
        if wire.fmt == 2:
            if giving_rc:
                lines.append("set receiver_type = MSP")
                if o.port:
                    log("the board's receiver becomes MSP, for the tool's sticks: its own radio does nothing until "
                        "its configuration is put back")
            # a fake rangefinder with nothing to read is a hardware failure, and INAV refuses to arm
            fake = [i for i, line in enumerate(lines) if FAKE_RANGEFINDER.fullmatch(line.strip())]
            for i in fake:
                lines[i] = "set rangefinder_hardware = NONE"
            if fake:
                log("the configuration's fake rangefinder is off: frame format 2 cannot feed it")
        log("CLI: %d lines from %s" % (len(lines), ", ".join(configs) or "the tool"))
        refused = cli.apply(target, lines, o.baud, log, backup)
        if backup:
            log("the board's own configuration is in %s: paste it in INAV's CLI, then save, to put it back" % backup)
        if refused and o.strict_config:
            raise SystemExit("the configuration was not taken whole")
        if sitl:
            sitl.restarted()
        else:
            time.sleep(4.0)          # the board reboots after the save
    link = None
    end = time.monotonic() + 15.0
    while link is None:
        try:
            link = msp.Link(target, o.baud)
        except OSError:
            if time.monotonic() > end:
                raise
            time.sleep(0.5)
    link.wire = wire
    wait_boot(link, log)
    if o.port:
        wait_calibrated(link, log)
    st = link.request(msp.MSP2_INAV_STATUS, b"", 1.0)
    if st and len(st) >= 2:
        cycle = struct.unpack_from("<H", st)[0]
        log("INAV answers, main loop %d us" % cycle)
        if sitl and cycle > 2500:
            log("WARNING: the SITL's loop runs at %.0f Hz (Windows' timer): see --sitl-wsl" % (1e6 / max(cycle, 1)))
    else:
        log("WARNING: no answer to MSP2_INAV_STATUS on %s" % target)
    return link, sitl


def raise_sitl(sitl, log):
    """A SITL on Windows at high priority, in the background: finding its processes takes PowerShell 1-2 s, which
    would hold its first frames back."""
    if sitl and not sitl.wsl:
        threading.Thread(target=lambda: priority.raise_all(sitl.pids(), log, "the SITL"), daemon=True).start()


def arming_flags(status):
    """INAV's arming flags in an MSP2_INAV_STATUS reply, as text."""
    flags = struct.unpack_from("<I", status, 9)[0]
    return "arming flags: " + " ".join(ARMING_FLAGS.get(i, str(i)) for i in range(32) if flags >> i & 1)


def is_armed(link):
    st = link.request(msp.MSP2_INAV_STATUS, b"", 0.5)
    return bool(st and len(st) >= 13 and struct.unpack_from("<I", st, 9)[0] & 4)


class StateFeed:
    """The simulator's states as they come; while its physics stalls, the last one standing still: in HITL INAV keeps
    the last rates it was sent and integrates them as long as the stall lasts (58 deg of roll in 1.4 s, measured)."""

    def __init__(self, backend, first, now):
        self.backend, self.held, self.last_new = backend, first, now
        self.interval = STALL_S / 4          # between new states, averaged: a slower simulator is not a stalled one

    def next(self, clock=time.monotonic):
        """(state, stalled)"""
        truth = self.backend.wait_state(max(STALL_S, 4 * self.interval))
        now = clock()
        if truth is None:
            return self.held.still(), True
        if now - self.last_new < 1.0:
            self.interval += 0.05 * (now - self.last_new - self.interval)
        self.last_new, self.held = now, truth
        return truth, False


def inav_sensors(link):
    """The sensors INAV has, as MSP2_INAV_STATUS's bits (0 without an answer)."""
    st = link.request(msp.MSP2_INAV_STATUS, b"", 0.5)
    return struct.unpack_from("<H", st, 4)[0] if st and len(st) >= 6 else 0


def match_sensors(o, sensors, log, name, fmt=3):
    """A rangefinder INAV has gets the simulator's height over the ground: without readings INAV reports a hardware
    failure and refuses to arm."""
    if fmt == 2:
        o.rangefinder = False
        if sensors & SENSOR_RANGEFINDER:
            log("WARNING: INAV has a rangefinder that frame format 2 cannot feed: it reports a hardware failure and "
                "refuses to arm (rangefinder_hardware = NONE, or INAV 9.1 and later)")
    elif sensors & SENSOR_RANGEFINDER and not o.rangefinder:
        o.rangefinder = True
        log("INAV has a rangefinder: it gets %s's height over the ground (up to %.0f m)" % (name, RANGEFINDER_MAX_M))


class AttitudeCheck:
    """A plan arms once INAV's attitude agrees with the simulator's, as a pilot waits on the ground after power-up: with
    HITL_USE_IMU INAV estimates it from the simulated sensors, fast only in its first 20 s, and a multirotor armed on a
    heading still off flies a growing spiral in position hold."""

    def __init__(self, sensors, o, log, name):
        self.log, self.name = log, name
        # no compass, or one turned on purpose: no heading to compare
        self.heading = bool(sensors & SENSOR_MAG) and not o.mag_rotate
        self.ready_at = self.off = None

    def feed(self, sent, reply, t):
        if self.ready_at is not None or sent is None:
            return
        self.off = [abs((a - b + 1800) % 3600 - 1800) / 10.0
                    for a, b in zip(reply.attitude_dd, (sent.roll_dd, sent.pitch_dd, sent.yaw_dd))]
        if self.off[0] <= 3 and self.off[1] <= 3 and (self.off[2] <= 5 or not self.heading):
            self.ready_at = t
            self.log("INAV's attitude agrees with %s's" % self.name)

    def arm_switch(self, t):
        """Up 2 s in every 3, from 3 s into the flight and once the attitude agrees."""
        if self.ready_at is None:
            return False
        start = max(3.0, self.ready_at)
        return t > start and (t - start) % 3 > 1

    def armed(self):
        """The log line for arming: with how far INAV's attitude was off, if a pilot armed before it agreed."""
        return "armed" if self.ready_at is not None else "armed with " + self.why()

    def why(self):
        off = tuple(self.off or (0, 0, 0))
        return "INAV's attitude %.0f/%.0f/%.0f deg off the simulator's (roll/pitch/heading)" % off


def leave_hitl(link, last_frame, giving_rc, log, wait_s=5.0):
    """Disarm first, then leave HITL: an armed INAV refuses the CLI and the eeprom writes that follow, and leaving
    HITL alone leaves it armed (the SIM receiver keeps the arm switch where it was)."""
    try:
        if giving_rc and last_frame is not None:
            last_frame.rc = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]
            last_frame.flags &= ~sf.FAILSAFE_TRIGGERED
            end = time.monotonic() + wait_s
            while time.monotonic() < end:
                link.write(link.wire.frame(last_frame))
                reply = sf.SimReply.decode(link.receive(msp.MSP_SIMULATOR, 0.05) or b"")
                if reply and not reply.armed:
                    break
                time.sleep(0.01)
            # pitch up closes the OSD's stats page: drawn without the simulated battery, it divides by zero cells,
            # which kills a SITL
            last_frame.rc[1] = 2000
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                link.write(link.wire.frame(last_frame))
                link.receive(msp.MSP_SIMULATOR, 0.05)
                time.sleep(0.01)
        link.send(msp.MSP_SIMULATOR, sf.LEAVE_HITL)
        time.sleep(0.5)
        if is_armed(link):
            log("INAV is still armed: disarm it with the radio; settings and the diff cannot be saved while armed")
            end = time.monotonic() + 30.0
            while time.monotonic() < end and is_armed(link):
                time.sleep(0.5)
    except (OSError, ConnectionError):
        pass


def run(backend, o):
    log = Console(o.quiet)
    plan = planmod.build(o.plan, o.plan_params) if o.plan else None
    schedule = faultmod.Schedule(faultmod.parse(o.fault))
    font = None
    if o.osd:
        if importlib.util.find_spec("PySide6") is None:
            log("OSD: PySide6 is not installed (pip install PySide6): no OSD this time")
        else:
            font = osdmod.find_font(o.osd_font, log)
    logfile = writer = None
    if o.log:
        logfile = open(o.log, "w", newline="")
        writer = csv.writer(logfile)
        writer.writerow(LOG_COLUMNS)
    link = sitl = overlay = osd_sock = saved_site = frame = None
    screen = osdmod.Screen()
    last_osd = 0.0

    reply = None
    motor_us = 1000
    debug = [0] * 8
    servos, motors = [], []
    outputs_in_reply = False
    rate_checked = False
    rate_from = None
    last_servo = last_status = 0.0
    armed = False
    armed_at = None
    t0 = time.monotonic()
    frames = missed = 0
    report = t0
    stalled_note = 0.0
    result = 0
    crashed = False
    landed_since = None
    plan_memo = {}
    try:
        priority.set_priority(os.getpid())
        # the simulator first, so its sensors reach INAV right after its boot: INAV settles its attitude fast only in
        # its first 20 s, which on a real aircraft are spent on the ground
        backend.start(log)
        log("%s connected" % backend.name)
        link, sitl = connect(o, log)
        raise_sitl(sitl, log)
        found = inav_sensors(link)
        match_sensors(o, found, log, backend.name, link.wire.fmt)
        sensors = SensorModel(o)
        check = AttitudeCheck(found, o, log, backend.name)
        need_motors, servo_hz = backend.needs()
        hwnd = backend.window_handle() if font else None
        if font and not hwnd:
            log("OSD: %s's window not found, no OSD this time" % backend.name)
        elif font:
            overlay = subprocess.Popen([sys.executable, "-m", "inavsim.osd_overlay", "--port", str(o.osd_port),
                                        "--font", font, "--hwnd", str(hwnd), "--parent", str(os.getpid())])
            osd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            log("OSD over the %s window (font %s)" % (backend.name, font))
        t0 = report = time.monotonic()
        truth = backend.wait_state(5.0)
        if truth is not None and truth.crashed and hasattr(backend, "reset"):
            # it can tip over while INAV is set up
            backend.reset(log, "the model is lying crashed")
            truth = backend.wait_state(5.0)
        if truth is None:
            raise SystemExit("no state from %s" % backend.name)
        feed = StateFeed(backend, truth, time.monotonic())
        if o.site:
            saved_site = set_site_option(link, truth, o.site, log)
        while True:
            now = time.monotonic()
            t = now - t0
            if o.duration and t > o.duration:
                log("duration reached")
                break
            truth, stalled = feed.next()
            if stalled:
                if getattr(backend, "failed", None):
                    log(backend.failed + ": the flight ends here")
                    result = 1
                    break
                if now - feed.last_new > 30:
                    log("%s's physics has not moved for 30 s: the flight ends here" % backend.name)
                    result = 1
                    break
                if now - feed.last_new > 3 and now - stalled_note > 10:
                    stalled_note = now
                    log("%s's physics is not moving: a menu open, a crash, or the simulator paused" % backend.name)
            if truth.crashed and not crashed:
                log("the model crashed")
                crashed = True
                if o.stop_on_crash or plan:
                    break

            rc, radio_lost, phase = None, False, ""
            if plan:
                rc, radio_lost, phase = planmod.sticks(plan, None if armed_at is None else t - armed_at,
                                                       check.arm_switch(t), truth.agl, plan_memo)
                if phase == "end":
                    log("plan finished")
                    break
            elif o.rc == "sim":
                rc = backend.rc()
            active = schedule.active(now, None if armed_at is None else t - armed_at, debug[0], log)

            frame = sensors.base_frame(truth, now, gps=not stalled)
            info = sensors.apply(frame, truth, now, active, motor_us, armed)
            frame.rc = rc
            if radio_lost or "failsafe" in active:
                frame.flags |= sf.FAILSAFE_TRIGGERED
            if (need_motors or servo_hz) and link.wire.fmt == 3:
                frame.flags |= sf.OUTPUTS
            wanted = {msp.MSP_SIMULATOR}
            try:
                # a reply that came late would pass for this frame's, and every frame after would be one behind
                link.drain()
                out = link.wire.frame(frame)
                # a firmware without the outputs in the reply gets the two requests
                if need_motors and not outputs_in_reply:
                    out += msp.request_v2(msp.MSP_MOTOR)
                    wanted.add(msp.MSP_MOTOR)
                if servo_hz and not outputs_in_reply and (servo_hz >= 1000 or now - last_servo >= 1.0 / servo_hz):
                    last_servo = now
                    out += msp.request_v2(msp.MSP_SERVO)
                    wanted.add(msp.MSP_SERVO)
                link.write(out)                 # one write, one TCP segment
                got = link.receive_many(wanted, 0.05)
            except (OSError, ConnectionError) as e:
                log("INAV connection lost: %s" % e)
                result = 1
                break
            if msp.MSP_MOTOR in got:
                motors = list(struct.unpack_from("<%dH" % (len(got[msp.MSP_MOTOR]) // 2), got[msp.MSP_MOTOR]))
            if msp.MSP_SERVO in got:
                servos = list(struct.unpack_from("<%dH" % (len(got[msp.MSP_SERVO]) // 2), got[msp.MSP_SERVO]))
            reply = sf.SimReply.decode(got.get(msp.MSP_SIMULATOR, b""), bool(frame.flags & sf.OUTPUTS))
            if reply is None:
                missed += 1
                continue
            frames += 1
            if rate_from is None:
                rate_from = (now, frames)
            elif not rate_checked and now - rate_from[0] >= 3.0:
                rate_checked = True
                rate = (frames - rate_from[1]) / (now - rate_from[0])
                if o.port and not reply.airplane and rate < HITL_MULTIROTOR_FPS:
                    log("WARNING: INAV answers %.0f frames/s over its serial link: a multirotor in HITL needs about 200, "
                        "or its attitude loop oscillates and it tips over at take-off. A board without INAV's HITL "
                        "serial changes (#12323-#12325) answers one MSP command per serial run" % rate)
            if reply.motors is not None:
                if not outputs_in_reply:
                    log("INAV sends its motor and servo outputs in the reply")
                outputs_in_reply = True
                motors, servos = reply.motors, reply.servos
            if osd_sock and screen.feed(reply.osd) and now - last_osd >= 0.1:
                last_osd = now
                osd_sock.sendto(screen.pack(), ("127.0.0.1", o.osd_port))
            armed = reply.armed
            motor_us = reply.throttle_us
            debug[reply.debug_index] = reply.debug_value
            backend.set_outputs(reply, motors, servos)
            check.feed(frame, reply, t)

            if armed and armed_at is None:
                armed_at = t
                log(check.armed())
            if plan and armed_at is None and t > 10 and now - last_status >= 10:
                last_status = now
                why = None
                if check.ready_at is None:
                    why = check.why()
                else:
                    d = link.request(msp.MSP2_INAV_STATUS, b"", 0.1)
                    if d and len(d) >= 13:
                        why = arming_flags(d)
                        if o.port and "NAVIGATION_UNSAFE" in why:
                            f = link.request(msp.MSP_FEATURE, b"", 0.1)
                            if f and len(f) >= 4 and not struct.unpack_from("<I", f)[0] & FEATURE_GPS:
                                why += " (%s)" % GPS_FEATURE_OFF
                if why:
                    if t > ARM_TIMEOUT_S:
                        log("INAV did not arm in %.0f s: %s" % (ARM_TIMEOUT_S, why))
                        result = 1
                        break
                    log("not armed, %s" % why)
            if writer:
                writer.writerow(["%.3f" % t, "%.4f" % truth.time, phase, int(armed), "%.7f" % (frame.lat / 1e7),
                                 "%.7f" % (frame.lon / 1e7), "%.2f" % truth.alt_asl,
                                 "" if truth.agl is None else "%.2f" % truth.agl,
                                 "" if truth.airspeed is None else "%.2f" % truth.airspeed, "%.2f" % truth.groundspeed,
                                 "%.3f" % truth.vel_ned[0], "%.3f" % truth.vel_ned[1], "%.3f" % truth.vel_ned[2],
                                 frame.roll_dd, frame.pitch_dd, frame.yaw_dd] + ["%.0f" % v for v in frame.acc_mg]
                                + ["%.1f" % v for v in frame.gyro_dps]
                                + ["%.0f" % frame.pressure_pa, "%.2f" % info["baro_low_m"], info["new_gps"],
                                   info["range_cm"], "+".join(active), reply.roll, reply.pitch, reply.yaw,
                                   reply.throttle, rc[2] if rc else ""] + list(reply.attitude_dd) + debug
                                + [" ".join("%.2f" % c for c in getattr(backend, "last_channels", []))])
            if now - report >= 10 and not o.quiet:
                log("%-14s INAV %.0f frames/s (%d missed), %s, %s m over the ground, %.1f m/s"
                    % (phase or ("armed" if armed else "disarmed"), frames / (now - report), missed, backend.stats(),
                       "?" if truth.agl is None else "%.1f" % truth.agl,
                       truth.airspeed if truth.airspeed is not None else truth.groundspeed))
                frames = missed = 0
                report = now
            if plan and armed_at is not None and not armed and t - armed_at > 5:
                log("disarmed")
                break
            # stopped on the ground but still armed: INAV did not see the landing
            on_ground = (armed and armed_at is not None and t - armed_at > 20 and truth.agl is not None
                         and truth.agl < 0.5 and truth.groundspeed < 0.3 and abs(truth.vel_ned[2]) < 0.1)
            landed_since = (landed_since if landed_since is not None else now) if on_ground else None
            if plan and landed_since is not None and now - landed_since > LANDED_ARMED_S:
                log("INAV still armed %.0f s after the model stopped on the ground: the flight ends here"
                    % LANDED_ARMED_S)
                result = 1
                break
    except KeyboardInterrupt:
        log("stopped")
        result = 1
    finally:
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            _cleanup(o, log, backend, link, sitl, frame, plan, saved_site, overlay, logfile)
        finally:
            signal.signal(signal.SIGINT, previous)
    return 2 if crashed else result


def _step(log, what, fn, *args):
    try:
        fn(*args)
    except Exception as e:          # one failing step must not keep the others from running
        log("%s: %s" % (what, e))


def _cleanup(o, log, backend, link, sitl, frame, plan, saved_site, overlay, logfile):
    if link:
        _step(log, "leaving HITL", leave_hitl, link, frame, bool(plan) or o.rc == "sim", log)
        if saved_site:
            _step(log, "site: could not put the board's own back, set safehome 1 and its approach again",
                  restore_site, link, saved_site, log)
        if o.save_diff:
            # last: the save restarts the board
            _step(log, "diff not read", _save_diff, link, o.save_diff, log)
        _step(log, "closing INAV's link", link.close)
    _step(log, "closing %s" % backend.name, backend.close)
    if overlay:
        _step(log, "closing the OSD", overlay.terminate)
    if logfile:
        _step(log, "closing the log", logfile.close)
    if sitl and not o.keep_sitl:
        _step(log, "stopping the SITL", sitl.stop)


def _save_diff(link, path, log):
    with open(path, "w", encoding="utf-8") as f:
        f.write(cli.diff(link, "diff"))
    log("diff saved in %s (and on the board)" % path)

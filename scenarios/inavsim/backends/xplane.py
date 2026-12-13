"""X-Plane through the INAV X-Plane HITL plugin.

The plugin connects to this tool as it would to a SITL (Plugins > INAV HITL/SITL > Link > Connect to SITL > UART1,
with this PC's address); the tool connects to INAV (a SITL it starts, a SITL already running, or a flight controller)
and sits in between:
  - the plugin's MSP_SIMULATOR frames get the error models and faults, the sticks of a scripted flight (format 3 with
    RC) and the failsafe flag, then go to INAV;
  - every other request of the plugin (OSD, servos, settings) goes through untouched, and INAV's replies go back to it;
  - the tool reads X-Plane's own state over its UDP port (height over the ground, true airspeed, crash) and, for a
    scripted flight, resets the flight and takes X-Plane out of pause.
The plugin keeps its own sensor models (inavhitl.ini): leave them off when the tool's are on, or the errors add up."""
import csv
import os
import select
import signal
import socket
import struct
import time

from .. import faults as faultmod
from .. import geo
from .. import msp
from .. import plans as planmod
from .. import priority
from .. import simframe as sf
from ..runner import (ARM_TIMEOUT_S, FEATURE_GPS, GPS_FEATURE_OFF, MSP_SET_RAW_RC, AttitudeCheck, Console, _save_diff,
                      _step, arming_flags, connect, inav_sensors, leave_hitl, match_sensors, raise_sitl)
from ..sensors import SensorModel, Truth
from ..site import restore_site, set_site_option

DATAREFS = ("sim/flightmodel/position/y_agl", "sim/flightmodel/position/true_airspeed",
            "sim/flightmodel2/misc/has_crashed", "sim/flightmodel/position/latitude",
            "sim/flightmodel/position/longitude", "sim/flightmodel/position/elevation",
            "sim/flightmodel/position/psi", "sim/time/total_running_time_sec",
            "sim/joystick/joystick_pitch_augment", "sim/joystick/joystick_roll_augment",
            "sim/joystick/joystick_heading_augment", "sim/cockpit2/controls/parking_brake_ratio")
AGL, TAS, CRASHED, LAT, LON, ELEV, PSI, SIMTIME, AUG_PITCH, AUG_ROLL, AUG_HEADING, BRAKE = range(len(DATAREFS))
CHANGED_FOR_A_PLAN = (AUG_PITCH, AUG_ROLL, AUG_HEADING, BRAKE)
LOCAL_HOSTS = ("127.0.0.1", "localhost", "0.0.0.0")

LOG_COLUMNS = (["t", "sim_t", "phase", "armed", "lat", "lon", "alt_asl", "agl", "airspeed", "roll", "pitch", "yaw",
                "ax", "ay", "az", "gx", "gy", "gz", "pressure", "baro_low_m", "new_gps", "range_cm", "faults",
                "out_roll", "out_pitch", "out_yaw", "out_throttle", "rc_throttle", "inav_roll", "inav_pitch",
                "inav_yaw"] + ["debug%d" % i for i in range(8)]
               + ["inav_alt_cm", "inav_vz_cms", "inav_baro_alt_cm", "nav_mode", "nav_state"])
MSP_ALTITUDE = 109
MSP_NAV_STATUS = 121


class Done(Exception):
    """The run ends here, for the reason logged."""


class XPlaneUdp:
    def __init__(self, host, port=49000):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.setblocking(False)
        self.values = [0.0] * len(DATAREFS)
        self.got = set()            # the values X-Plane has sent at least once
        self.seen = 0.0

    def subscribe(self, hz=20):
        for i, name in enumerate(DATAREFS):
            self.sock.sendto(b"RREF\x00" + struct.pack("<ii400s", hz, i, name.encode()), self.addr)

    def dref(self, name, value):
        self.sock.sendto(b"DREF\x00" + struct.pack("<f500s", value, name.encode()), self.addr)

    def command(self, name):
        self.sock.sendto(b"CMND\x00" + name.encode() + b"\x00", self.addr)

    def load_aircraft(self, acf):
        # ACFN (index, path, padding, livery): X-Plane 11 crashed on the combined ACPR
        self.sock.sendto(b"ACFN\x00" + struct.pack("<i150s2xi", 0, acf.encode(), 0), self.addr)

    def poll(self):
        while True:
            try:
                d, _ = self.sock.recvfrom(4096)
            except (BlockingIOError, ConnectionResetError, OSError):
                return
            if d[:4] == b"RREF":
                self.seen = time.monotonic()
                for k in range(5, len(d) - 7, 8):
                    i, v = struct.unpack_from("<if", d, k)
                    if 0 <= i < len(self.values):
                        self.values[i] = v
                        self.got.add(i)

    def close(self):
        for i, name in enumerate(DATAREFS):
            self.sock.sendto(b"RREF\x00" + struct.pack("<ii400s", 0, i, name.encode()), self.addr)
        self.sock.close()

    def wait_seen(self, wait_s):
        end = time.monotonic() + wait_s
        while len(self.got) < len(DATAREFS) and time.monotonic() < end:
            self.poll()
            time.sleep(0.05)
        return bool(self.seen)


class XPlane:
    name = "X-Plane"

    @staticmethod
    def add_arguments(p):
        g = p.add_argument_group("X-Plane")
        g.add_argument("--xplane-host", default="127.0.0.1", help="the PC running X-Plane (its UDP port 49000)")
        g.add_argument("--plugin-host", default="127.0.0.1", help="the address the plugin connects to (0.0.0.0: any)")
        g.add_argument("--plugin-port", type=int, default=5760,
                       help="the TCP port the plugin connects to: 5760 is its SITL UART1 (with --sitl, give the SITL "
                            "another --sitl-port)")
        g.add_argument("--xp-aircraft", metavar="ACF", help="the aircraft to load first, relative to X-Plane's folder "
                                                            "(a profile gives its own)")
        g.add_argument("--no-reset", action="store_true", help="with a plan: fly from where the aircraft is, without "
                                                               "X-Plane's reset to the start of the flight")
        g.add_argument("--diag", action="store_true", help="log INAV's own altitude estimate and navigation state "
                                                          "(four times a second)")
        g.add_argument("--no-connect", action="store_true",
                       help="leave the plugin's connection to you (Link > Connect to SITL > UART1); by default the "
                            "tool sends the plugin's inav_hitl/connect_sitl_uart1 command (this repository's plugin)")

    def __init__(self, o):
        self.o = o


XP_STALL_S = 0.1            # the plugin sends a frame every 6-7 ms (44 ms at most, measured)
REPLY_WAIT_S = 0.2          # a reply from INAV not in by then is taken as lost


def standing_still(frame):
    """A plugin frame with nothing moving: no rotation, gravity alone on the accelerometer, no new GPS fix."""
    frame.gyro_dps = [0.0, 0.0, 0.0]
    frame.acc_mg = list(geo.gravity_mg(frame.roll_dd, frame.pitch_dd, frame.yaw_dd))
    frame.flags &= ~sf.HAS_NEW_GPS_DATA
    return frame

def check_options(o, plan, faults):
    """What the proxy cannot fly: SystemExit with the reason."""
    if o.sitl and o.sitl_port == o.plugin_port:
        raise SystemExit("--sitl-port and --plugin-port are the same: give the SITL another port, e.g. --sitl-port 5770 "
                         "(INAV 8's SITL takes only 5760: give the plugin another one, e.g. --plugin-port 5761)")
    if o.tcp:
        host, _, port = o.tcp.rpartition(":")
        if host in LOCAL_HOSTS and port.isdigit() and int(port) == o.plugin_port:
            raise SystemExit("--tcp %s is the plugin's own port: start that SITL on another one (--tcpbaseport=5770)"
                             % o.tcp)
    if not plan and any(f.name == "failsafe" for f in faults):
        raise SystemExit("--fault failsafe needs --plan: the plugin sends no radio, the failsafe flag acts on the "
                         "sticks of a plan")


def run(o):
    log = Console(o.quiet)
    plan = planmod.build(o.plan, o.plan_params) if o.plan else None
    faults = faultmod.parse(o.fault)
    check_options(o, plan, faults)
    schedule = faultmod.Schedule(faults)
    if o.current_sensor:
        log("--current-sensor ignored: the plugin's frames carry no current")
        o.current_sensor = False
    logfile = writer = None
    if o.log:
        logfile = open(o.log, "w", newline="")
        writer = csv.writer(logfile)
        writer.writerow(LOG_COLUMNS)
    xp = XPlaneUdp(o.xplane_host)
    link = sitl = plugin = server = saved_site = last_frame = None
    xplane_before = {}
    xplane_priority = {}
    crashed = False
    result = 0
    sensors = SensorModel(o)
    from_plugin, from_inav = msp.Splitter(), msp.Splitter()
    own = {}                      # our own requests to INAV awaiting a reply: cmd -> count
    armed = False
    armed_at = check = None
    debug = [0] * 8
    motor_us = 1000
    t0 = report = time.monotonic()
    last_status = last_diag = 0.0
    frames = 0
    phase = ""
    in_flight, sent_at, pending = False, 0.0, None
    last_payload, last_plugin_at = None, 0.0
    seen_format = seen_outputs = None
    outputs = ["", "", "", ""]
    inav_attitude = ["", "", ""]
    diag = ["", "", "", "", ""]
    plan_memo = {}

    def ask(cmd):
        own[cmd] = own.get(cmd, 0) + 1
        link.send(cmd)

    def send(frame, now):
        """A plugin frame to INAV, with the plan's sticks, the error models and the faults applied now."""
        nonlocal phase, in_flight, sent_at, frames, last_frame
        t = now - t0
        v = xp.values
        truth = Truth(time=v[SIMTIME], lat=frame.lat / 1e7, lon=frame.lon / 1e7, alt_asl=frame.alt_cm / 100.0,
                      agl=v[AGL] if xp.seen else None, airspeed=v[TAS] if xp.seen else None)
        rc, radio_lost = None, False
        if plan:
            rc, radio_lost, phase = planmod.sticks(plan, None if armed_at is None else t - armed_at,
                                                   check.arm_switch(t), truth.agl, plan_memo)
            if phase == "end":
                log("plan finished")
                raise Done
        active = schedule.active(now, None if armed_at is None else t - armed_at, debug[0], log)
        info = sensors.apply(frame, truth, now, active, motor_us, armed)
        frame.rc = rc
        if radio_lost or "failsafe" in active:
            frame.flags |= sf.FAILSAFE_TRIGGERED
        link.write(link.wire.frame(frame))
        in_flight, sent_at = True, now
        frames += 1
        last_frame = frame
        if writer:
            writer.writerow(["%.3f" % t, "%.3f" % v[SIMTIME], phase, int(armed), "%.7f" % (frame.lat / 1e7),
                             "%.7f" % (frame.lon / 1e7), "%.2f" % (frame.alt_cm / 100.0),
                             "%.2f" % v[AGL], "%.2f" % v[TAS], frame.roll_dd, frame.pitch_dd, frame.yaw_dd]
                            + ["%.0f" % x for x in frame.acc_mg] + ["%.1f" % x for x in frame.gyro_dps]
                            + ["%.0f" % frame.pressure_pa, "%.2f" % info["baro_low_m"], info["new_gps"],
                               info["range_cm"], "+".join(active)] + outputs + [rc[2] if rc else ""]
                            + inav_attitude + debug + diag)

    try:
        # the plugin's port first: a port in use stops the run before anything is changed
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            # Windows' SO_REUSEADDR would let this bind next to a SITL already listening there
            server.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((o.plugin_host, o.plugin_port))
        server.listen(1)
        xp.subscribe()
        if o.xp_aircraft:
            # the aircraft's plugin comes with it, so before the plugin is asked to connect
            xp.load_aircraft(o.xp_aircraft)
            log("X-Plane: loading %s" % o.xp_aircraft)
            time.sleep(15)
        if plan and not o.no_reset:
            xp.command("sim/operation/reset_flight")
            log("X-Plane: flight reset")
            time.sleep(6)
        priority.set_priority(os.getpid())
        xplane_priority = priority.raise_all(priority.pids_of("X-Plane.exe"), log, "X-Plane")
        seen = xp.wait_seen(10.0)
        if not seen:
            log("WARNING: X-Plane does not answer on its UDP port (%s:49000)" % o.xplane_host)
        if plan:
            if seen:
                # only what X-Plane has sent: a value not in yet would be put back as 0
                xplane_before = {i: xp.values[i] for i in CHANGED_FOR_A_PLAN if i in xp.got}
            # the plugin's yoke goes through X-Plane's stability augmentation unless it is off; out of pause, brakes off
            for i in CHANGED_FOR_A_PLAN:
                xp.dref(DATAREFS[i], 0.0)
            xp.command("sim/operation/pause_off")

        link, sitl = connect(o, log)
        raise_sitl(sitl, log)
        found = inav_sensors(link)
        match_sensors(o, found, log, "X-Plane", link.wire.fmt)
        check = AttitudeCheck(found, o, log, "X-Plane")
        if o.site and seen:
            # before the plugin is in: these requests wait for their replies, which would swallow the plugin's
            v = xp.values
            truth = Truth(time=v[SIMTIME], lat=v[LAT], lon=v[LON], alt_asl=v[ELEV], yaw_dd=round(v[PSI] * 10) % 3600)
            saved_site = set_site_option(link, truth, o.site, log)
        elif o.site:
            log("--site ignored: X-Plane's position is unknown (no answer on its UDP port)")
        log("waiting for the plugin on %s:%d (Link > Connect to SITL > UART%d)"
            % (o.plugin_host, o.plugin_port, max(1, o.plugin_port - 5759)))
        if not o.no_connect:
            xp.command("inav_hitl/disconnect")
            time.sleep(1.0)
            xp.command("inav_hitl/connect_sitl_uart%d" % max(1, o.plugin_port - 5759))
        # short waits, so Ctrl-C gets through on Windows; the plugin comes with its aircraft, without it nobody connects
        server.settimeout(0.5)
        end = None if o.no_connect else time.monotonic() + 60.0
        while plugin is None:
            try:
                plugin, _ = server.accept()
            except socket.timeout:
                if end and time.monotonic() > end:
                    log("the plugin did not connect in 60 s: is the aircraft that carries it loaded in X-Plane?")
                    result = 1
                    raise Done
        plugin.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        plugin.setblocking(False)
        log("plugin connected")
        t0 = report = time.monotonic()
        waitable = [s for s in (plugin, link.sock, xp.sock) if s is not None]

        while True:
            if link.sock is not None:
                select.select(waitable, [], [], 0.005)       # woken by whichever has something
            now = time.monotonic()
            t = now - t0
            if o.duration and t > o.duration:
                log("duration reached")
                break
            xp.poll()
            v = xp.values
            if v[CRASHED] > 0.5 and not crashed:
                log("the model crashed")
                crashed = True
                if o.stop_on_crash or plan:
                    break

            try:
                data = plugin.recv(65536)
                if not data:
                    log("the plugin disconnected")
                    break
            except (BlockingIOError, InterruptedError):
                data = b""
            for version, direction, cmd, payload, raw in from_plugin.feed(data):
                if version == 2 and cmd == msp.MSP_SIMULATOR and payload and payload[0] in (2, 3):
                    frame = sf.SimFrame.feeding(payload)
                    if frame is None:
                        link.write(raw)          # the plugin leaving HITL, or a frame INAV judges itself
                        continue
                    asked = bool(frame.flags & sf.OUTPUTS)
                    if seen_format != (payload[0], asked):
                        seen_format = (payload[0], asked)
                        log("the plugin sends format %d%s" % (payload[0], ", asking for the outputs" if asked else ""))
                    # one frame in flight to INAV at a time, the newest held meanwhile (stock INAV answers one MSP
                    # command per serial run, and a plugin sending every X-Plane frame would overflow its queue); the
                    # plugin flags new GPS data on one frame only, so a frame passed over hands that flag on
                    if pending is not None:
                        frame.flags |= pending.flags & sf.HAS_NEW_GPS_DATA
                    pending = frame
                    last_payload, last_plugin_at = payload, now
                else:
                    link.write(raw)
            if not in_flight or now - sent_at >= REPLY_WAIT_S:
                if pending is not None:
                    send(pending, now)
                    pending = None
                elif last_payload and now - last_plugin_at > XP_STALL_S and now - sent_at >= 0.02:
                    # X-Plane stalled: in HITL INAV keeps the last rates it was sent and integrates them meanwhile
                    send(standing_still(sf.SimFrame.decode(last_payload)), now)
            for version, direction, cmd, payload, raw in from_inav.feed(link.read()):
                if own.get(cmd):
                    own[cmd] -= 1
                    if cmd == MSP_ALTITUDE and len(payload) >= 10:
                        alt, vz, baro_alt = struct.unpack_from("<ihi", payload)
                        diag[0:3] = [alt, vz, baro_alt]
                    if cmd == MSP_NAV_STATUS and len(payload) >= 2:
                        diag[3:5] = [payload[0], payload[1]]
                    if cmd == msp.MSP2_INAV_STATUS and len(payload) >= 13:
                        why = arming_flags(payload)
                        if t > ARM_TIMEOUT_S:
                            log("INAV did not arm in %.0f s: %s" % (ARM_TIMEOUT_S, why))
                            result = 1
                            raise Done
                        log("not armed, %s" % why)
                        if o.port and "NAVIGATION_UNSAFE" in why:
                            ask(msp.MSP_FEATURE)
                    if cmd == msp.MSP_FEATURE and len(payload) >= 4 and not struct.unpack_from("<I", payload)[0] & FEATURE_GPS:
                        log(GPS_FEATURE_OFF)
                    continue
                if version == 2 and cmd == msp.MSP_SIMULATOR:
                    # the reply to a frame of ours: a stop frame the plugin sent goes on as it is
                    asked = bool(in_flight and last_frame is not None and last_frame.flags & sf.OUTPUTS)
                    reply = sf.SimReply.decode(payload, asked)
                    if reply and asked and seen_outputs != (reply.motors is not None):
                        seen_outputs = reply.motors is not None
                        log("INAV's reply %s the outputs" % ("carries" if seen_outputs else "does not carry"))
                    if reply:
                        check.feed(last_frame, reply, t)
                        armed = reply.armed
                        motor_us = reply.throttle_us
                        debug[reply.debug_index] = reply.debug_value
                        outputs = [reply.roll, reply.pitch, reply.yaw, reply.throttle]
                        inav_attitude = list(reply.attitude_dd)
                    in_flight = False
                    if pending is not None:
                        send(pending, time.monotonic())
                        pending = None
                if cmd == MSP_SET_RAW_RC:
                    continue                 # the answer to our sticks (INAV 8 and 9.0)
                plugin.sendall(raw)
            if armed and armed_at is None:
                armed_at = t
                log(check.armed())
            if plan and armed_at is not None and not armed and t - armed_at > 5:
                log("disarmed")
                break
            if o.diag and now - last_diag >= 0.25:
                last_diag = now
                ask(MSP_ALTITUDE)
                ask(MSP_NAV_STATUS)
            if plan and armed_at is None and t > 10 and now - last_status >= 10:
                last_status = now
                if check.ready_at is not None:
                    ask(msp.MSP2_INAV_STATUS)
                elif t > ARM_TIMEOUT_S:
                    log("INAV did not arm in %.0f s: %s" % (ARM_TIMEOUT_S, check.why()))
                    result = 1
                    raise Done
                else:
                    log("not armed, %s" % check.why())
            if now - report >= 10:
                if not o.quiet:
                    log("%-14s %.0f frames/s to INAV, %.1f m over the ground, %.1f m/s"
                        % (phase or ("armed" if armed else "disarmed"), frames / max(now - report, 1e-3), v[AGL],
                           v[TAS]))
                frames = 0
                report = now
            if link.sock is None and not data:
                time.sleep(0.0005)
    except Done:
        pass
    except KeyboardInterrupt:
        log("stopped")
        result = 1
    except OSError as e:
        log("connection lost: %s" % e)
        result = 1
    finally:
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN)       # a second Ctrl-C must not cut the cleanup short
        try:
            for sock in (plugin, server):
                if sock:
                    _step(log, "closing the plugin's socket", sock.close)
            if link:
                _step(log, "leaving HITL", leave_hitl, link, last_frame, bool(plan), log)
                if saved_site:
                    _step(log, "site: could not put the board's own back", restore_site, link, saved_site, log)
                if o.save_diff:
                    # last: the save restarts the board
                    _step(log, "diff not read", _save_diff, link, o.save_diff, log)
                _step(log, "closing INAV's link", link.close)
            for i, value in xplane_before.items():
                # X-Plane's own settings as they were (stick augmentation, parking brake)
                _step(log, "X-Plane: %s not put back" % DATAREFS[i], xp.dref, DATAREFS[i], value)
            _step(log, "closing X-Plane's socket", xp.close)
            _step(log, "X-Plane's priority not put back", priority.restore, xplane_priority)
            if logfile:
                _step(log, "closing the log", logfile.close)
            if sitl and not o.keep_sitl:
                _step(log, "stopping the SITL", sitl.stop)
        finally:
            signal.signal(signal.SIGINT, previous)
    return 2 if crashed else result

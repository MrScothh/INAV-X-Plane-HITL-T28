"""inavsim for X-Plane: INAV in SITL or HITL through the INAV X-Plane HITL plugin, with scripted flights, sensor error
models and faults. The plugin connects to this tool as to a SITL; the tool connects to INAV.

    python -m inavsim xplane --profile t28 --sitl inav_SITL --sitl-port 5770 --plan takeoff_rth
    python -m inavsim xplane --port COM3 --plan takeoff_rth --fault gps_lost@60+20
    python -m inavsim plans                                     the scripted flights
    python -m inavsim faults                                    the faults

The tool connects the plugin itself (its inav_hitl/connect_sitl_uart1 command; --no-connect to do it by hand: Plugins >
INAV HITL/SITL > Link > Connect to SITL > UART1). Run python -m inavsim xplane --help for every option."""
import argparse
import sys

from . import faults as faultmod
from . import profile
from . import plans as planmod
from .backends import xplane


def floats(text):
    return [float(v) for v in text.split(",")]


def common_arguments(p):
    g = p.add_argument_group("profile")
    g.add_argument("--profile", metavar="NAME", help="an aircraft profile: profiles/xplane/NAME, or a folder; its "
                                                     "configuration and plan numbers (options given here win)")
    g = p.add_argument_group("INAV")
    who = g.add_mutually_exclusive_group(required=True)
    who.add_argument("--sitl", metavar="EXE", help="start this INAV SITL build (no --sim) and fly it")
    who.add_argument("--tcp", metavar="HOST:PORT", help="a SITL already running without --sim, on a port other than the plugin's, e.g. "
                                                          "127.0.0.1:5770")
    who.add_argument("--port", help="HITL: a flight controller's serial port, e.g. COM3 or /dev/ttyACM0")
    g.add_argument("--baud", type=int, default=115200)
    g.add_argument("--sitl-wsl", metavar="DISTRO", help="on Windows: run the --sitl build (INAV's Linux SITL) in this WSL "
                                                     "distribution, at INAV's loop rate instead of Windows' 66 Hz")
    g.add_argument("--sitl-port", type=int, default=5760, help="the started SITL's TCP base port (UART1)")
    g.add_argument("--sitl-dir", default="sitl_run", help="the started SITL's folder: its eeprom.bin and sitl.log")
    g.add_argument("--keep-sitl", action="store_true", help="leave the started SITL running at the end")
    g.add_argument("--config", action="append", metavar="FILE",
                   help="CLI commands applied before the flight, then saved (repeatable); on a flight controller "
                        "this changes its configuration")
    g.add_argument("--strict-config", action="store_true", help="stop if INAV refuses a configuration line")

    g = p.add_argument_group("pilot")
    g.add_argument("--plan", choices=planmod.PLANS, help="a scripted flight (receiver_type = SIM; MSP on INAV 8 and 9.0)")
    g.add_argument("--plan-param", action="append", default=[], metavar="KEY=VALUE",
                   help="a plan number for this aircraft (see python -m inavsim plans); a profile sets its own")
    g.add_argument("--rc", choices=("fc", "sim"), default="fc",
                   help="without --plan: fc, the radio bound to the flight controller; sim, the simulator's own "
                        "controller as the receiver (receiver_type = SIM; MSP on INAV 8 and 9.0)")
    g.add_argument("--site", type=floats, metavar="M[,SIDE[,ALT]]",
                   help="safehome 1 and its landing approach M metres ahead of the model, landing the way it faces, "
                        "circuit on the left (SIDE 0) or right (1), the approach ALT m over it (15); the board's own "
                        "are put back at the end")

    g = p.add_argument_group("sensors")
    g.add_argument("--no-pitot", action="store_true", help="no airspeed sensor (a virtual pitot can still run)")
    g.add_argument("--rangefinder", action="store_true",
                   help="the height over the ground as a rangefinder, to 10 m (on by itself when INAV has one)")
    g.add_argument("--range-offset", type=float, default=0.0, metavar="CM",
                   help="the rangefinder reads CM more than the height over the ground (one mounted high)")
    g.add_argument("--range-min", type=float, default=0.0, metavar="CM",
                   help="under CM the rangefinder sees nothing, as a sensor too close to the ground")
    g.add_argument("--range-noise", type=float, default=0.0, metavar="CM", help="rangefinder noise, standard deviation")
    g.add_argument("--current-sensor", action="store_true", help="the simulator's battery current as a current sensor")
    g.add_argument("--use-imu", action=argparse.BooleanOptionalAction, default=True,
                   help="INAV estimates its attitude from the plugin's gyro and accelerometer, as on a real board "
                        "(default); --no-use-imu: the plugin's own choice (attitude_use_sensors in inavhitl.ini)")
    g.add_argument("--sensor-noise", action="store_true",
                   help="gyro, accelerometer, barometer and compass noise measured on a real aeroplane")
    g.add_argument("--mag-current", action="store_true", help="the compass disturbed by the motor current")
    g.add_argument("--mag-rotate", type=float, default=0.0, metavar="DEG", help="the compass turned about its z axis")
    g.add_argument("--baro-error", type=float, default=0.0, metavar="K",
                   help="the barometer reads K m low per (m/s)^2 of airspeed (a static port in the airflow)")
    g.add_argument("--baro-ground", type=floats, metavar="E,H", help="the barometer E m low at the ground, 0 at H m")
    g.add_argument("--baro-noise", type=lambda s: (floats(s) + [0.25])[:2], metavar="SIGMA[,TAU]",
                   help="correlated barometer noise of SIGMA m, time constant TAU s")
    g.add_argument("--gps-delay", type=float, default=0.0, metavar="S", help="the GPS S seconds late")
    g.add_argument("--fault", action="append", metavar="NAME@WHEN[+S]",
                   help="a fault at WHEN seconds after arming (or state:N, when debug[0] is N), for S seconds or to the "
                        "end; repeatable or comma separated. python -m inavsim faults lists them")
    g.add_argument("--seed", type=int, default=1, help="the noise sequence")

    g = p.add_argument_group("OSD")
    g.add_argument("--osd", action=argparse.BooleanOptionalAction,
                   help="a SITL gets an OSD (MSP DisplayPort, PAL grid, configs/osd_sitl.txt) for the plugin to draw; "
                        "profiles turn it on. A flight controller sends its own")
    g = p.add_argument_group("output")
    g.add_argument("--log", metavar="CSV", help="every frame: what INAV was sent, its outputs, attitude and debug values")
    g.add_argument("--duration", type=float, default=0, metavar="S", help="stop after S seconds (0: never)")
    g.add_argument("--stop-on-crash", action="store_true", help="stop when the simulator reports a crash (a plan "
                                                                "always stops there)")
    g.add_argument("--save-diff", metavar="FILE", help="after the flight: INAV's diff into FILE, then save on the board "
                                                       "(keeps what AUTO TUNE learnt)")
    g.add_argument("--quiet", action="store_true")


def main(argv=None):
    if sys.version_info < (3, 11):
        # BooleanOptionalAction needs 3.9; before 3.11 a sub-millisecond sleep on Windows waits 15.6 ms, a 60 Hz loop
        raise SystemExit("inavsim needs Python 3.11 or newer (this is %s)" % sys.version.split()[0])
    ap = argparse.ArgumentParser(prog="inavsim", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)
    p = sub.add_parser("xplane", help="fly INAV in X-Plane through the INAV HITL plugin")
    common_arguments(p)
    xplane.XPlane.add_arguments(p)
    sub.add_parser("plans", help="list the scripted flights")
    sub.add_parser("faults", help="list the faults")
    o = ap.parse_args(argv)
    if o.command == "plans":
        print(planmod.__doc__)
        for name in planmod.PLANS:
            print("  %-18s %s" % (name, planmod.DESCRIPTIONS[name]))
        print("\nPlan numbers (--plan-param KEY=VALUE):")
        for k, v in planmod.DEFAULTS.items():
            print("  %-18s %s" % (k, v))
        return 0
    if o.command == "faults":
        print(faultmod.__doc__)
        for name, text in faultmod.FAULTS.items():
            print("  %-20s %s" % (name, text))
        return 0
    if o.rc == "sim":
        ap.error("--rc sim is RealFlight's: in X-Plane the sticks come from your radio or from --plan")
    o.plan_params = {}
    if o.profile:
        profile.apply(o, "xplane", p)
    for item in o.plan_param:
        key, _, value = item.partition("=")
        if key not in planmod.DEFAULTS:
            ap.error("unknown plan number %s" % key)
        o.plan_params[key] = float(value)
    return xplane.run(o)


if __name__ == "__main__":
    sys.exit(main())

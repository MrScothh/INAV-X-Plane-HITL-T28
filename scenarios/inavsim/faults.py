"""Faults injected during a flight: NAME@WHEN[+DURATION].
WHEN is seconds after arming, or state:N for the moment INAV's debug value 0 equals N (for example the landing state
with debug_mode = AUTOLAND). Without +DURATION the fault lasts to the end."""
import sys
from dataclasses import dataclass

FAULTS = {
    "gps_lost": "no more fixes (the GPS times out)",
    "gps_frozen": "the receiver goes on sending the same fix",
    "gps_jump": "the position jumps 100 m north",
    "gps_drift": "the position drifts north at 1 m/s, the velocity stays true",
    "gps_altitude": "the GPS altitude 50 m high",
    "pitot_failure": "the airspeed sensor reports a failure",
    "pitot_stuck": "the airspeed stuck at 64 km/h",
    "mag_zero": "the compass reads zero (a dead sensor)",
    "baro_stuck": "the barometer stuck at its last reading",
    "rangefinder_failure": "the rangefinder sees nothing",
    "failsafe": "the radio link lost (receiver failsafe)",
}


@dataclass
class Fault:
    name: str
    at: float = None          # seconds after arming
    state: int = None         # or when debug[0] equals this
    duration: float = None
    started: float = None     # wall time it began
    ended: bool = False


def parse(specs):
    """--fault values, repeatable or comma separated."""
    out = []
    for spec in specs or []:
        for item in spec.split(","):
            name, _, when = item.strip().partition("@")
            if name not in FAULTS:
                sys.exit("unknown fault %s; known: %s" % (name, ", ".join(FAULTS)))
            when, _, duration = (when or "0").partition("+")
            f = Fault(name, duration=float(duration) if duration else None)
            if when.startswith("state:"):
                f.state = int(when[6:])
            else:
                f.at = float(when)
            out.append(f)
    return out


class Schedule:
    def __init__(self, faults):
        self.faults = faults

    def active(self, now, since_arming, debug0, log=print):
        """{name: wall time it began} for the faults on now; since_arming is None before arming."""
        on = {}
        for f in self.faults:
            if f.ended:
                continue
            if f.started is None and since_arming is not None:
                if (f.at is not None and since_arming >= f.at) or (f.state is not None and debug0 == f.state):
                    f.started = now
                    log("fault %s on%s" % (f.name, "" if f.at is not None else " (debug[0] = %d)" % f.state))
            if f.started is not None:
                if f.duration is not None and now - f.started >= f.duration:
                    f.ended = True
                    log("fault %s off" % f.name)
                    continue
                on[f.name] = f.started
        return on

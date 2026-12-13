"""Scripted flights: the sticks and switches a pilot would give, sent as RC in the MSP_SIMULATOR frames
(receiver_type = SIM on the board).

Channels: 1 roll, 2 pitch, 3 throttle, 4 yaw (AETR), 5 ARM, 6 flight mode (1000 ANGLE, 1500 NAV POSHOLD, 2000 MANUAL),
7 landing gear (gear_down_ch7 / gear_up_ch7), 8 NAV RTH high, AUTO TUNE in the middle (channel 7 of a model
with gear and flaps on it stays theirs).
configs/*.txt and the profiles set the board up that way.

A plan is a list of steps (seconds after arming, phase, roll, pitch, throttle, yaw, extra); a value may be a function
of the time since the step began; extra: rth, failsafe (the radio lost), mode ("angle", "poshold", "manual"),
gear_up, autotune. A step named "end" stops the flight.

The numbers that depend on the aircraft (take-off throttle, rotation, climb, cruise) are parameters: a profile sets
them for its model, DEFAULTS are a middle of the road."""

MODE = {"angle": 1000, "poshold": 1500, "manual": 2000}
DEFAULTS_CLIMB_PITCH = 1400     # the climb back of keep_agl: a nose-up stick under fw_autotune_min_stick

DEFAULTS = {
    "takeoff_throttle": 1850,    # full power for the take-off roll, reached at 400 us/s
    "rotate_at": 2.5,            # seconds after the throttle comes up
    "rotate_pitch": 1300,        # pitch stick for the rotation (ANGLE: a nose-up angle)
    "climb_at": 8.0,
    "climb_pitch": 1400,
    "climb_throttle": 1750,
    "climb_until": 25.0,         # then the next phase of the plan
    "cruise_throttle": 1600,
    "cruise_pitch": 1480,
    "gear_down_ch7": 1000,       # channel 7 with the gear down, and up: a model with gear and flaps on one channel
    "gear_up_ch7": 2000,         # (as the X-Plane T-28: 1500 down with half flaps, 1000 up) sets its own
    "tune_min_agl": 60.0,         # autotune: under this height the plan climbs back (sticks under the tuning threshold)
    "hover_climb": 1800,         # multirotor: throttle stick for the climb in POSHOLD
    "hover_climb_s": 10.0,
    "hover_climb_manual": 0,     # 1: climb in ANGLE for a POSHOLD that climbs too slowly; hover_climb is then the
                                 # throttle stick, a little over hover, for hover_climb_s
    "hover_away_s": 6.0,         # seconds flown forward in POSHOLD before the RTH
}


def _ramp(start, end, per_s):
    return lambda t: min(end, start + per_s * t)


def _takeoff(p):
    return [
        (0, "takeoff roll", 1500, 1500, _ramp(1100, p["takeoff_throttle"], 400), 1500, {}),
        (p["rotate_at"], "rotate", 1500, p["rotate_pitch"], p["takeoff_throttle"], 1500, {}),
        (p["climb_at"], "climb", 1500, p["climb_pitch"], p["climb_throttle"], 1500, {"gear_up": True}),
    ]


def _hover(p):
    t = 1 + p["hover_climb_s"]
    return [
        (0, "spool up", 1500, 1500, 1000, 1500, {"mode": "poshold"}),
        (1, "climb", 1500, 1500, p["hover_climb"], 1500, {"mode": "angle" if p["hover_climb_manual"] else "poshold"}),
        (t, "hover", 1500, 1500, 1500, 1500, {"mode": "poshold"}),
        # away from home in POSHOLD (the pitch stick asks for a speed), so the RTH that follows has a way to come back
        (t + 3, "away", 1500, 1300, 1500, 1500, {"mode": "poshold"}),
        (t + 3 + p["hover_away_s"], "hover away", 1500, 1500, 1500, 1500, {"mode": "poshold"}),
    ]


def _autotune(p):
    """Sharp full-stick inputs, one axis at a time, in HORIZON with AUTO TUNE on, while circling gently (a roll stick
    under fw_autotune_min_stick keeps the aircraft near the field without tuning)."""
    t0 = p["climb_until"] + 10
    cruise = p["cruise_throttle"]
    steps = [(p["climb_until"], "level off", 1500, p["cruise_pitch"], cruise, 1500, {"gear_up": True})]
    t = t0
    # in ANGLE: full stick asks for the angle limit at the axis' rate, so FF is learnt while the aircraft stays
    # within its angle limits and levels itself (HORIZON's rate part half-looped it and spiralled it down)
    moves = [("roll right", 2000, 1500, 1500, 0.8), ("roll left", 1000, 1500, 1500, 0.8),
             ("pitch up", 1500, 1000, 1500, 0.6), ("pitch down", 1500, 2000, 1500, 0.4),
             ("yaw right", 1500, 1500, 2000, 0.8), ("yaw left", 1500, 1500, 1000, 0.8)]
    guard = {"mode": "angle", "autotune": True,
             "keep_agl": (p["tune_min_agl"], p["tune_min_agl"] + 25, p["climb_throttle"])}
    for _ in range(int(p.get("autotune_rounds", 8))):
        # height back between rounds, with the sticks under fw_autotune_min_stick
        for name, roll, pitch, yaw, hold in moves:
            steps.append((t, name, roll, pitch, cruise, yaw, guard))
            steps.append((t + hold, "recover", 1600, 1500, cruise, 1500, guard))
            t += hold + 3.0
    # out of AUTO TUNE before the landing, as INAV's documentation asks
    steps.append((t, "rth", 1500, 1500, 1500, 1500, {"rth": True}))
    return steps


def build(name, params=None):
    p = dict(DEFAULTS)
    p.update(params or {})
    steps = _build(name, p)
    # channel 7 of each step: the gear's position for this model, up while tuning
    out = []
    for start, phase, roll, pitch, throttle, yaw, extra in steps:
        extra = dict(extra)
        extra["ch7"] = int(p["gear_up_ch7"] if extra.get("gear_up") or extra.get("autotune") else p["gear_down_ch7"])
        out.append((start, phase, roll, pitch, throttle, yaw, extra))
    return out


def _build(name, p):
    end_air = (900, "end", 1500, 1500, 1000, 1500, {})
    end_mr = (600, "end", 1500, 1500, 1000, 1500, {})
    after = p["climb_until"]
    if name == "takeoff_rth":
        # the gear down again for INAV's landing (on a model with gear and flaps on one channel, half flaps too)
        return _takeoff(p) + [(after, "rth", 1500, 1500, 1500, 1500, {"rth": True}), end_air]
    if name == "takeoff_failsafe":
        return _takeoff(p) + [(after, "failsafe", 1500, 1500, 1500, 1500, {"failsafe": True}), end_air]
    if name == "takeoff_circuit":
        return _takeoff(p) + [
            (after - 3, "turn out", 1700, 1450, p["cruise_throttle"], 1500, {"gear_up": True}),
            (after + 5, "cruise", 1500, p["cruise_pitch"], p["cruise_throttle"], 1500, {"gear_up": True}),
            (after + 30, "rth", 1500, 1500, 1500, 1500, {"rth": True}), end_air]
    if name == "takeoff_cruise":
        return _takeoff(p) + [(after, "cruise", 1500, p["cruise_pitch"], p["cruise_throttle"], 1500,
                               {"gear_up": True}), end_air]
    if name == "autotune":
        return _takeoff(p) + _autotune(p) + [end_air]
    after_hover = 1 + p["hover_climb_s"] + 3 + p["hover_away_s"] + 4
    if name == "hover_rth":
        return _hover(p) + [(after_hover, "rth", 1500, 1500, 1500, 1500, {"mode": "poshold", "rth": True}), end_mr]
    if name == "hover_failsafe":
        return _hover(p) + [(after_hover, "failsafe", 1500, 1500, 1500, 1500, {"mode": "poshold", "failsafe": True}),
                            end_mr]
    if name == "hover":
        return _hover(p) + [end_mr]
    if name == "hover_land":
        # the pilot's landing in POSHOLD: throttle stick at the bottom, INAV descends at its manual rate until the
        # landing detector sees the stick low and the quad stopped
        return _hover(p) + [(after_hover, "land", 1500, 1500, 1000, 1500, {"mode": "poshold"}), end_mr]
    raise KeyError(name)


DESCRIPTIONS = {
    "takeoff_rth": "aeroplane: runway take-off, climb, RTH with INAV's landing",
    "takeoff_failsafe": "aeroplane: runway take-off, climb, then the radio lost (failsafe procedure)",
    "takeoff_circuit": "aeroplane: take-off, a turn out, cruise, then RTH",
    "takeoff_cruise": "aeroplane: take-off and straight cruise, for trim and estimator checks",
    "autotune": "aeroplane: take-off, AUTO TUNE manoeuvres in ANGLE on each axis (FF), then RTH (configs/autotune_airplane.txt)",
    "hover_rth": "multirotor: climb in POSHOLD, fly away from home, then RTH with landing",
    "hover_failsafe": "multirotor: climb in POSHOLD, fly away from home, then the radio lost",
    "hover": "multirotor: climb in POSHOLD and fly away from home, then hover",
    "hover_land": "multirotor: climb in POSHOLD, fly away from home, then land there with the throttle stick at the bottom",
}
PLANS = sorted(DESCRIPTIONS)


def _value(v, t):
    return v(t) if callable(v) else v


def sticks(plan, since_arming, arm_switch_up, agl=None, memo=None):
    """(channels, radio lost, phase) at since_arming seconds (None: not armed yet), for a plan from build(). agl and
    memo (a dict kept by the caller) serve the steps with keep_agl (low, high, throttle): under low the plan climbs
    until high."""
    if since_arming is None:
        # disarmed in ANGLE, gear down; the arm switch is cycled until the board arms, since a switch raised while
        # something else blocked arming must come down again before the board takes it
        return ([1500, 1500, 1000, 1500, 2000 if arm_switch_up else 1000, 1000, plan[0][6]["ch7"], 1000],
                False, "arming")
    k = max(i for i, step in enumerate(plan) if step[0] <= since_arming)
    start, phase, roll, pitch, throttle, yaw, extra = plan[k]
    t = since_arming - start
    keep = extra.get("keep_agl")
    if keep and agl is not None and memo is not None:
        if agl < keep[0]:
            memo["climbing"] = True
        elif agl > keep[1]:
            memo["climbing"] = False
        if memo.get("climbing"):
            phase, roll, pitch, yaw = "height back", 1600, DEFAULTS_CLIMB_PITCH, 1500
            throttle = keep[2]
    mode = MODE[extra.get("mode", "angle")]
    ch8 = 2000 if extra.get("rth") else 1500 if extra.get("autotune") else 1000
    return ([_value(roll, t), _value(pitch, t), _value(throttle, t), _value(yaw, t), 2000, mode, extra["ch7"], ch8],
            bool(extra.get("failsafe")), phase)

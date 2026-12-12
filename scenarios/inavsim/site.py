"""Safehome 1 and its fixed-wing landing approach placed where the model stands; the board's own put back after.
Changed in RAM only: INAV picks its safehome there when it arms, and the stored ones stay untouched (a board restarted
after an interrupted run has its own back; no flash write, which stalls a flight controller for a moment)."""
import math
import struct
import sys

from . import geo
from . import msp

APPROACH_ALT_M = 15.0       # default height of the approach over the landing point


def set_site(link, truth, distance_m, right_circuit=False, log=print, approach_alt_m=APPROACH_ALT_M):
    """Safehome 1 distance_m ahead of the model, landing the way it faces, the approach approach_alt_m over it (the
    final's slope is that over nav_fw_land_approach_length); returns the board's own, to restore."""
    heading = round(truth.yaw_dd / 10.0) % 360
    lat, lon = geo.offset(truth.lat, truth.lon, distance_m * math.cos(math.radians(heading)),
                          distance_m * math.sin(math.radians(heading)))
    old_home = link.request(msp.MSP2_INAV_SAFEHOME, b"\x00", 1.0)
    old_approach = link.request(msp.MSP2_INAV_FW_APPROACH, b"\x00", 1.0)
    if not old_home or not old_approach:
        sys.exit("the board does not answer the safehome and approach reads")
    link.request(msp.MSP2_INAV_SET_SAFEHOME, struct.pack("<BBii", 0, 1, round(lat * 1e7), round(lon * 1e7)), 1.0)
    link.request(msp.MSP2_INAV_SET_FW_APPROACH,
                 struct.pack("<BIIBhhB", 0, round(approach_alt_m * 100), 0, int(right_circuit), -(heading or 360), 0,
                             0), 1.0)
    log("site: safehome 1 %.0f m ahead, landing towards %d, approach %.0f m over it, circuit on the %s"
        % (distance_m, heading, approach_alt_m, "right" if right_circuit else "left"))
    return old_home, old_approach


def set_site_option(link, truth, site, log=print):
    """set_site with --site M[,SIDE[,ALT]] as the option gives it."""
    return set_site(link, truth, site[0], bool(site[1]) if len(site) > 1 else False, log,
                    site[2] if len(site) > 2 else APPROACH_ALT_M)


def restore_site(link, saved, log=print):
    old_home, old_approach = saved
    # the safehome first: setting it resets its approach
    ok = link.request(msp.MSP2_INAV_SET_SAFEHOME, old_home, 1.0) is not None
    ok = link.request(msp.MSP2_INAV_SET_FW_APPROACH, old_approach, 1.0) is not None and ok
    log("site: the board's safehome 1 and approach put back%s" % ("" if ok else " (no answer)"))

"""Aircraft profiles: profiles/<simulator>/<name>/profile.json, the INAV configuration tuned in the simulator for one
model, with the simulator options and plan numbers it flies with. Options given on the command line win."""
import json
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "profiles")


def find(name, simulator):
    for d in (name, os.path.join(ROOT, simulator, name)):
        if os.path.isfile(os.path.join(d, "profile.json")):
            return os.path.abspath(d)
    have = sorted(os.listdir(os.path.join(ROOT, simulator))) if os.path.isdir(os.path.join(ROOT, simulator)) else []
    sys.exit("no profile %s for %s; there are: %s" % (name, simulator, ", ".join(have) or "none"))


def apply(o, simulator, parser):
    d = find(o.profile, simulator)
    with open(os.path.join(d, "profile.json"), encoding="utf-8") as f:
        p = json.load(f)
    if p.get("simulator") != simulator:
        sys.exit("profile %s is for %s, not %s" % (d, p.get("simulator"), simulator))
    for key, value in p.get("options", {}).items():
        dest = key.replace("-", "_")
        if getattr(o, dest) == parser.get_default(dest):
            setattr(o, dest, value)
    o.config = [os.path.join(d, c) for c in p.get("configs", [])] + (o.config or [])
    # the simulator's own model and airport, when the simulator takes them (RealFlight: --rf-vehicle, --rf-airport)
    for key, dest in (("model", "rf_vehicle"), ("airport", "rf_airport")):
        if p.get(key) and hasattr(o, dest) and getattr(o, dest) is None:
            setattr(o, dest, p[key])
    o.plan_params.update(p.get("plan", {}))
    print("profile %s: %s, model \"%s\"" % (os.path.basename(d), p.get("description", ""), p.get("model", "")),
          flush=True)
    return p

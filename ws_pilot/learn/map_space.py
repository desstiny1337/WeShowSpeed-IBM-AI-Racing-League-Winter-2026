"""Search space of the MapDriver ES: theta in [0,1]^d  <->  MapParams overrides (BOUNDS of map_driver). Python 3.9."""
from dataclasses import asdict

import numpy as np

from ws_pilot.expert.map_driver import BOUNDS, OFFLINE, MapParams

# default tuned set: 9 offline (change the racing-line table, rebuilt per candidate) + 9 runtime
TUNE = ["mu", "brake_scale", "crest_k", "dip_a", "surf_pow", "margin_open", "margin_wall", "margin_pit", "df",
        "v_scale", "look_t", "t_lead", "k_e", "k_acc_m", "k_brk_m", "brake_dead_m", "dev_max", "fb_m"]


# BOUNDS keys known when C07 was run; keys added to map_driver.BOUNDS later are picked up by tune "auto" / "all"
C07_KEYS = ["mu", "brake_scale", "margin_wall", "margin_open", "margin_pit", "surf_pow", "crest_k", "dip_a", "df", "opt_pow",
            "v_scale", "t_lead", "look_t", "look_min", "look_max", "k_e", "k_ang", "k_acc_m", "k_brk_m", "brake_dead_m",
            "dev_max", "fb_m", "sens_k", "dev_slow", "k_dev"]


def new_bounds_keys():
    return [k for k in BOUNDS if k not in C07_KEYS]


def tunable_names(tune=None):
    """None -> TUNE (C07); "auto" -> TUNE + every key added to BOUNDS after C07; "all" -> every BOUNDS key; or an explicit list."""
    if tune == "auto":
        names = list(TUNE) + new_bounds_keys()
    elif tune == "all":
        names = list(BOUNDS)
    else:
        names = list(tune) if tune else list(TUNE)
    bad = [n for n in names if n not in BOUNDS]
    if bad:
        raise KeyError("not in map BOUNDS: %s" % bad)
    return names


def default_theta(names, start=None):
    """theta of MapParams defaults; `start` (dict of map overrides, e.g. the general ES result) replaces the defaults it names."""
    d = asdict(MapParams())
    d.update({k: v for k, v in (start or {}).items() if k in d})
    return np.array([min(1.0, max(0.0, (d[n] - BOUNDS[n][0]) / (BOUNDS[n][1] - BOUNDS[n][0]))) for n in names])


def theta_to_overrides(theta, names):
    return {n: BOUNDS[n][0] + float(min(1.0, max(0.0, t))) * (BOUNDS[n][1] - BOUNDS[n][0])
            for n, t in zip(names, theta)}


def needs_rebuild(map_overrides):
    return any(k in OFFLINE for k in (map_overrides or {}))
